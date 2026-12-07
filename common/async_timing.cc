/*
 *  asyncfpga3 npnr: cycle-time timing for bundled-data asynchronous circuits (see async_timing.h).
 *
 *  The model.  The template's graph has a node per periodic edge of a net and an arc u -> v per enabling relation:
 *  u's net enters the cell that drives v's net, which takes cell_ps, and the edge happens tokens(e) iterations
 *  later.  An arc's weight is cell_ps plus the wire from u's driver to that cell.  The period is the maximum cycle
 *  ratio  max_C sum(w) / sum(tokens),  which is what eventgraph.py measures from the routed GLS (its check.txt), so
 *  with the template's own wires this reproduces the route's P to the ps.
 *
 *  Criticality.  For every arc, the slack of the WORST cycle through it -- how much its wire can grow before the
 *  period does: s(e) = r(e) + d_r(v -> u), with r the reduced costs at the period (longest-path potentials) and d_r
 *  the shortest path in them.  criticality = max(0, 1 - s / (SCALE * P)).  Every cycle counts, not only those through
 *  the critical one, so pulling one cycle together does not quietly stretch another (research's region lever,
 *  2026-11-2x; the crit file of 2026-11-29 saw only cycles through the critical set).
 *
 *  Wire delays are in the judge's units (prjxray Elmore, cells/gls/fid/xray_delay.py, at the band the graph was timed
 *  at: 0.21 into a matched-delay element, 0.288 elsewhere):
 *   - routed connection: nextpnr's own route delay, mapped linearly (fitted on v14 binary_search s1's 21737 routed
 *     connections, r = 0.983: fast_min = 0.9203 d - 247.6, slow_max = 0.9905 d + 374.1);
 *   - placed, slice to slice: a fit of the judge's delay on the distance between the two slices (CLB columns and
 *     rows), same slice, and the net's fanout (17032 connections, r = 0.888);
 *   - otherwise nextpnr's predictDelay mapped as a routed delay; an unplaced end keeps the template's wire.
 *
 *  Environment: NEXTPNR_ASYNC_GRAPH (the template; unset = off), NEXTPNR_ASYNC_SCALE (criticality window, default 0.15
 *  of P), NEXTPNR_ASYNC_KEEP_STA=1 (keep the analyser's criticality on kernel nets the graph does not name; default 0:
 *  every net driven inside the kernel, bridge_i.udut.*, gets the graph's criticality or 0), NEXTPNR_ASYNC_DATA=k
 *  (default 0: off): every kernel connection into or out of a unit with a matched delay gets k x the criticality of that delay's
 *  arcs -- the data path a line matches sets its length in the flow.
 */

#include "async_timing.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <queue>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <unordered_map>
#include <vector>
#include "log.h"
#include "nextpnr.h"
#include "util.h"

NEXTPNR_NAMESPACE_BEGIN

namespace {

struct AArc
{
    int u = 0, v = 0, o = 0;
    double cell = 0, wire0 = 0, band = 0.288;
    IdString sink;
    NetInfo *ni = nullptr;
    std::vector<size_t> users;
};

struct AState
{
    bool tried = false, ok = false;
    std::string file;
    double P0 = 0;
    int n = 0;
    std::vector<std::vector<std::string>> names;
    std::vector<AArc> arcs;
    int mapped = 0;
    double scale = 0.15, data_k = 0, dpath_k = 0;
    // NEXTPNR_ASYNC_DPATH_ALL=c: every unit with a delay line gets at least criticality c for DPATH (with a template:
    // the units off the critical cycles too; without one, the only source of criticality: template-free DPATH)
    double dpath_all = 0;
    bool keep_sta = false;
    // NEXTPNR_ASYNC_RDISC=x (< 1; needs the template's E / C lines): a rising arc into, out of or inside a delay line of
    // at least NEXTPNR_ASYNC_RDISC_MIN (3) elements gets x times its cycle criticality on its connection.  The flow
    // sizes every line so its whole request path covers its data, so a shorter rising hop on a line's path only buys
    // the line more elements; the placement effort is worth more on what the flow keeps (control arcs, falling edges,
    // and through DPATH the data paths).  DPATH's line criticality stays the arcs' own.  A line of 1-2 elements is at
    // (or near) its floor and keeps its arcs' criticality.
    double rdisc = 1;
    int rdisc_min = 3;
    std::vector<char> edge;               // per node: 'R', 'F' or '-' (E lines)
    std::vector<std::string> cellname;    // per node: the cell that drives its net (C lines)
    std::vector<char> absorbed;           // per arc
    int calls = 0;
    // results of the last evaluation
    std::vector<double> w, crit;
    double lam = -1;
    std::vector<int> cyc;
};

AState S;

double env_d(const char *n, double dflt)
{
    const char *e = getenv(n);
    return (e != nullptr && *e) ? atof(e) : dflt;
}

std::vector<std::string> split_tab(const std::string &l)
{
    std::vector<std::string> f;
    size_t a = 0;
    while (true) {
        size_t b = l.find('\t', a);
        f.push_back(l.substr(a, b == std::string::npos ? std::string::npos : b - a));
        if (b == std::string::npos)
            break;
        a = b + 1;
    }
    return f;
}

bool is_kernel(const IdString &name, const Context *ctx)
{
    const std::string &s = name.str(ctx);
    return s.compare(0, 14, "bridge_i.udut.") == 0;
}

// template-free DPATH: always, unless NEXTPNR_ASYNC_GRAPH names a template (adopted with flow v16 as
// NEXTPNR_ASYNC_DPATH=1 NEXTPNR_ASYNC_DPATH_ALL=1; constants since a17: k = 1, all lines)
const double kDpathK = 1, kDpathAll = 1, kCtrlC = 0.95;
bool tf_on()
{
    static const bool on = [] {
        const char *f = getenv("NEXTPNR_ASYNC_GRAPH");
        return f == nullptr || !*f;
    }();
    return on;
}

bool load(Context *ctx)
{
    if (S.tried)
        return S.ok;
    S.tried = true;
    const char *f = getenv("NEXTPNR_ASYNC_GRAPH");
    if (f == nullptr || !*f)
        return false;
    S.file = f;
    S.scale = env_d("NEXTPNR_ASYNC_SCALE", 0.15);
    S.data_k = env_d("NEXTPNR_ASYNC_DATA", 0);
    S.dpath_k = kDpathK;
    S.dpath_all = kDpathAll;
    S.keep_sta = env_d("NEXTPNR_ASYNC_KEEP_STA", 0) != 0;
    S.rdisc = env_d("NEXTPNR_ASYNC_RDISC", 1);
    S.rdisc_min = int(env_d("NEXTPNR_ASYNC_RDISC_MIN", 3));
    std::ifstream in(f);
    if (!in)
        log_error("async-timing: NEXTPNR_ASYNC_GRAPH %s: cannot open\n", f);
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty())
            continue;
        auto fl = split_tab(line);
        if (fl[0] == "P" && fl.size() >= 4) {
            S.P0 = atof(fl[1].c_str());
            S.n = atoi(fl[2].c_str());
            S.names.assign(S.n, {});
            S.edge.assign(S.n, '-');
            S.cellname.assign(S.n, "");
        } else if (fl[0] == "N" && fl.size() >= 3) {
            int id = atoi(fl[1].c_str());
            if (id < 0 || id >= S.n)
                log_error("async-timing: node id %d out of range\n", id);
            S.names[id].assign(fl.begin() + 2, fl.end());
        } else if (fl[0] == "C" && fl.size() >= 3) {
            int id = atoi(fl[1].c_str());
            if (id >= 0 && id < S.n)
                S.cellname[id] = fl[2];
        } else if (fl[0] == "E" && fl.size() >= 3) {
            int id = atoi(fl[1].c_str());
            if (id >= 0 && id < S.n && !fl[2].empty())
                S.edge[id] = fl[2][0];
        } else if (fl[0] == "A" && fl.size() >= 8) {
            AArc a;
            a.u = atoi(fl[1].c_str());
            a.v = atoi(fl[2].c_str());
            a.o = atoi(fl[3].c_str());
            a.cell = atof(fl[4].c_str());
            a.wire0 = atof(fl[5].c_str());
            a.band = atof(fl[6].c_str());
            a.sink = ctx->id(fl[7]);
            if (a.u < 0 || a.u >= S.n || a.v < 0 || a.v >= S.n)
                log_error("async-timing: arc %d -> %d out of range\n", a.u, a.v);
            S.arcs.push_back(a);
        }
    }
    for (auto &a : S.arcs) {
        NetInfo *ni = nullptr;
        for (auto &nm : S.names[a.u]) {
            IdString id = ctx->id(nm);
            auto it = ctx->nets.find(id);
            if (it == ctx->nets.end()) {
                auto al = ctx->net_aliases.find(id);
                if (al != ctx->net_aliases.end())
                    it = ctx->nets.find(al->second);
            }
            if (it != ctx->nets.end()) {
                ni = it->second.get();
                break;
            }
        }
        if (ni == nullptr)
            continue;
        for (size_t i = 0; i < ni->users.size(); i++)
            if (ni->users.at(i).cell != nullptr && ni->users.at(i).cell->name == a.sink)
                a.users.push_back(i);
        if (!a.users.empty()) {
            a.ni = ni;
            S.mapped++;
        }
    }
    S.absorbed.assign(S.arcs.size(), 0);
    if (S.rdisc < 1) {
        // the delay line a cell belongs to ("X.chain.g[i].u" -> X), and each line's element count in this netlist
        auto line_of = [](const std::string &cn) -> std::string {
            size_t p = cn.find(".chain.g[");
            return p == std::string::npos ? std::string() : cn.substr(0, p);
        };
        std::unordered_map<std::string, int> nel;
        for (auto &c : ctx->cells) {
            std::string x = line_of(c.first.str(ctx));
            if (!x.empty())
                nel[x]++;
        }
        int na = 0, nr = 0, nfloor = 0;
        for (size_t e = 0; e < S.arcs.size(); e++) {
            auto &a = S.arcs[e];
            if (S.edge[a.v] != 'R')
                continue;
            nr++;
            std::string x = line_of(a.sink.str(ctx));
            if (x.empty())
                x = line_of(S.cellname[a.u]);
            if (x.empty())
                continue;
            auto it = nel.find(x);
            if (it == nel.end() || it->second < S.rdisc_min) {
                nfloor++;
                continue;
            }
            S.absorbed[e] = 1;
            na++;
        }
        log_info("async-timing: NEXTPNR_ASYNC_RDISC %.2f: %d of %d rising arcs into / out of / inside a delay line of >= "
                 "%d elements get x%.2f on their connections (%d on shorter lines keep theirs); %d lines in the netlist\n",
                 S.rdisc, na, nr, S.rdisc_min, S.rdisc, nfloor, int(nel.size()));
    }
    log_info("async-timing: template %s: P %.0f ps, %d nodes, %d arcs, %d mapped to (net, sink cell) connections; "
             "window %.2f P%s%s%s\n",
             f, S.P0, S.n, int(S.arcs.size()), S.mapped, S.scale, S.keep_sta ? ", analyser kept on unnamed nets" : "",
             S.data_k > 0 ? stringf(", data paths at %.2f x their line", S.data_k).c_str() : "",
             S.dpath_k > 0 ? stringf(", data paths by slack at %.2f x their line", S.dpath_k).c_str() : "");
    S.ok = !S.arcs.empty();
    return S.ok;
}

// the judge's delay from one of nextpnr's (a routed delay or predictDelay), fitted on the event graph's own arcs of
// v14 binary_search s1 (541 control connections; 0.642 d + 126 into delay elements, 0.650 d + 130 elsewhere, r 0.87):
// a fit over every routed connection (0.94 d - 69) is ruled by long harness nets and reads the cycle 16 % short
double from_npnr(double d, double band)
{
    return std::max(150.0, (0.642 + 0.1 * (band - 0.21)) * d + 126 + 51 * (band - 0.21));
}

bool slice_xy(const Context *ctx, BelId bel, int &x, int &y)
{
    IdString t = ctx->getBelType(bel);
    if (t != id_SLICE_LUTX && t != id_SLICE_FFX && t != id_CARRY4 && t != id_SELMUX2_1)
        return false;
    const auto &site = ctx->getBelSiteRef(bel);
    const char *nm = site.name.get();
    if (strncmp(nm, "SLICE_", 6) != 0)
        return false;
    x = site.site_x;
    y = site.site_y;
    return true;
}

double net_wire(const Context *ctx, const NetInfo *ni, size_t user, double band, double fallback)
{
    const PortRef &usr = ni->users.at(user);
    const CellInfo *dc = ni->driver.cell, *sc = usr.cell;
    if (dc == nullptr || sc == nullptr || dc->bel == BelId() || sc->bel == BelId())
        return fallback;
    if (!ni->wires.empty()) {
        WireId dst = ctx->getNetinfoSinkWire(ni, usr);
        if (dst != WireId() && ni->wires.count(dst))
            return from_npnr(ctx->getNetinfoRouteDelay(ni, usr), band);
    }
    double e = async_wire_estimate(ctx, ni, usr, band);
    return e >= 0 ? e : fallback;
}

// maximum cycle ratio by cycle improvement: Bellman-Ford longest paths at the current ratio; a positive cycle has a
// larger ratio, so take it and repeat.  Leaves the potentials (longest paths at the final ratio) in d.
double max_cycle_ratio(int n, const std::vector<AArc> &A, const std::vector<double> &w, std::vector<double> &d,
                       std::vector<int> &cyc, double lam_start = 0)
{
    std::vector<int> pred;
    double lam = lam_start;
    std::vector<int> keep = cyc;
    cyc.clear();
    for (int round = 0; round < 200; round++) {
        d.assign(n, 0.0);
        pred.assign(n, -1);
        int last = -1;
        for (int it = 0; it <= n; it++) {
            last = -1;
            for (size_t e = 0; e < A.size(); e++) {
                double nd = d[A[e].u] + w[e] - lam * A[e].o;
                if (nd > d[A[e].v] + 1e-6) {
                    d[A[e].v] = nd;
                    pred[A[e].v] = int(e);
                    last = A[e].v;
                }
            }
            if (last == -1)
                break;
        }
        if (last == -1) {
            if (cyc.empty())
                cyc = keep;
            return lam;
        }
        int x = last;
        for (int i = 0; i < n && x != -1; i++)
            x = pred[x] == -1 ? -1 : A[pred[x]].u;
        if (x == -1)
            return lam;
        std::vector<int> c;
        int y = x;
        do {
            int e = pred[y];
            if (e == -1)
                return lam;
            c.push_back(e);
            y = A[e].u;
        } while (y != x && int(c.size()) <= n);
        double W = 0, O = 0;
        for (int e : c) {
            W += w[e];
            O += A[e].o;
        }
        if (O <= 0) {
            log_warning("async-timing: a cycle of %d arcs has no token (weight %.0f ps)\n", int(c.size()), W);
            return lam;
        }
        double r = W / O;
        if (r <= lam + 1e-9)
            return lam;
        lam = r;
        std::reverse(c.begin(), c.end());
        cyc = c;
    }
    return lam;
}

// evaluate the graph at the current placement / route: weights, period, worst-cycle criticality per arc
void evaluate(Context *ctx)
{
    size_t m = S.arcs.size();
    // A mapped arc's user indices are found again on every evaluation: the netlist changes between calls
    // (NEXTPNR_LUT_A6 disconnects and reconnects LUT inputs, which reorders those nets' users), and an index kept from
    // load() then names another sink or none (farm arms PAT / PATD: lfsrfind and divmodu died in users.at()).
    for (auto &a : S.arcs) {
        if (a.ni == nullptr)
            continue;
        a.users.clear();
        for (size_t i = 0; i < a.ni->users.size(); i++)
            if (a.ni->users.at(i).cell != nullptr && a.ni->users.at(i).cell->name == a.sink)
                a.users.push_back(i);
    }
    S.w.assign(m, 0);
    for (size_t e = 0; e < m; e++) {
        auto &a = S.arcs[e];
        double wire = a.wire0;
        if (a.ni != nullptr && !a.users.empty()) {
            double mx = -1;
            for (size_t u : a.users)
                mx = std::max(mx, net_wire(ctx, a.ni, u, a.band, a.wire0));
            wire = mx;
        }
        S.w[e] = a.cell + wire;
    }
    std::vector<double> d;
    S.lam = max_cycle_ratio(S.n, S.arcs, S.w, d, S.cyc);
    // reduced costs and, from every arc's head, the shortest way back
    std::vector<double> r(m);
    std::vector<std::vector<std::pair<int, double>>> adj(S.n);
    for (size_t e = 0; e < m; e++) {
        auto &a = S.arcs[e];
        r[e] = std::max(0.0, d[a.v] - d[a.u] - (S.w[e] - S.lam * a.o));
        adj[a.u].emplace_back(a.v, r[e]);
    }
    std::vector<std::vector<size_t>> by_head(S.n);
    for (size_t e = 0; e < m; e++)
        by_head[S.arcs[e].v].push_back(e);
    S.crit.assign(m, 0);
    const double INF = std::numeric_limits<double>::infinity();
    std::vector<double> dist(S.n);
    double win = S.scale * S.lam;
    for (int v = 0; v < S.n; v++) {
        if (by_head[v].empty())
            continue;
        std::fill(dist.begin(), dist.end(), INF);
        typedef std::pair<double, int> QE;
        std::priority_queue<QE, std::vector<QE>, std::greater<QE>> q;
        dist[v] = 0;
        q.emplace(0, v);
        while (!q.empty()) {
            auto t = q.top();
            q.pop();
            if (t.first > dist[t.second] || t.first > win)
                continue;
            for (auto &nx : adj[t.second]) {
                double nd = t.first + nx.second;
                if (nd < dist[nx.first]) {
                    dist[nx.first] = nd;
                    q.emplace(nd, nx.first);
                }
            }
        }
        for (size_t e : by_head[v]) {
            double s = r[e] + dist[S.arcs[e].u];
            if (s < win)
                S.crit[e] = std::max(0.0, 1.0 - s / win);
        }
    }
}

} // namespace

namespace {

// NEXTPNR_ASYNC_DPATH=k (default 0: off).  In the flow a matched delay line is sized to cover the data of its
// operator, so the period's share of a critical line follows that DATA's delay, not the line's own hops (a faster line
// just gets more elements).  For every unit whose delay line has a critical arc in the graph (criticality uc), its
// data cone -- the unit's kernel cells that are neither delay-line elements, nor latches (".lat."), nor handshake cells
// (the drivers of the graph's nodes) -- is timed as a DAG from the nets entering it (latch outputs, other units: time
// 0) to the connections leaving it, with the current wire delays (net_wire: routed, else the placement estimate) and
// nextpnr's own cell arcs (x 0.6, about the judge's band); D = the cone's longest path.  Each connection into, inside
// or out of the cone gets k * uc * max(0, 1 - slack / (0.25 D)), its slack measured against D: the inputs on the path
// that sets the line's length become critical, so the placer keeps them short and NEXTPNR_LUT_A6 / the pin delays
// give them the fast LUT pins.  Returns the number of connections it raised.
// Template-free DPATH's data cells (computed once): the kernel's combinational cells reached forward from a data
// source -- a latch (.lat.), a RAM or DSP output -- without crossing a delay-line
// element, a latch or a state node (a cell whose output feeds one of its own inputs: C nodes, arbiters).  What is not
// reached is handshake (joins, forks, C nodes take only requests).  A steer's or a mux's select gate is reached: its
// select is a data path, the one rule E sizes.
const std::unordered_set<IdString> &data_closure(Context *ctx)
{
    static std::unordered_set<IdString> dc;
    static bool done = false;
    if (done)
        return dc;
    done = true;
    auto is_state = [&](const CellInfo *c) {
        for (auto &pp : c->ports)
            if (pp.second.type == PORT_OUT && pp.second.net != nullptr)
                for (auto &u : pp.second.net->users)
                    if (u.cell == c)
                        return true;
        return false;
    };
    auto walkable = [&](const CellInfo *c) {
        if (c == nullptr || !is_kernel(c->name, ctx))
            return false;
        const std::string &cn = c->name.str(ctx);
        return cn.find(".chain.g[") == std::string::npos && cn.find(".lat.") == std::string::npos && !is_state(c);
    };
    auto is_source = [&](const CellInfo *d) {
        // not the harness: its requests (start, end) enter the kernel's merges and arbiters, which are handshake
        if (d == nullptr || !is_kernel(d->name, ctx))
            return false;
        const std::string &cn = d->name.str(ctx);
        if (cn.find(".lat.") != std::string::npos)
            return true;
        const std::string ty = d->type.str(ctx);
        return ty.find("RAMB") != std::string::npos || ty.find("DSP") != std::string::npos;
    };
    const IdString gnd = ctx->id("$PACKER_GND_NET"), vcc = ctx->id("$PACKER_VCC_NET");
    std::vector<const CellInfo *> q;
    for (auto &cp : ctx->cells) {
        const CellInfo *c = cp.second.get();
        if (!walkable(c))
            continue;
        for (auto &pp : c->ports)
            if (pp.second.type == PORT_IN && pp.second.net != nullptr && pp.second.net->name != gnd &&
                pp.second.net->name != vcc && is_source(pp.second.net->driver.cell)) {
                if (dc.insert(c->name).second)
                    q.push_back(c);
                break;
            }
    }
    while (!q.empty()) {
        const CellInfo *c = q.back();
        q.pop_back();
        for (auto &pp : c->ports) {
            if (pp.second.type != PORT_OUT || pp.second.net == nullptr)
                continue;
            for (auto &u : pp.second.net->users)
                if (walkable(u.cell) && dc.insert(u.cell->name).second)
                    q.push_back(u.cell);
        }
    }
    if (const char *e = getenv("NEXTPNR_ASYNC_DPATH_LOG"))
        if (atoi(e) >= 2) {
            std::vector<std::string> v;
            for (auto &n : dc)
                v.push_back(n.str(ctx));
            std::sort(v.begin(), v.end());
            for (auto &n : v)
                log_info("async-dpath: data cell %s\n", n.c_str() + 14);
        }
    return dc;
}

int data_path_crit(Context *ctx, NetCriticalityMap *net_crit, const std::unordered_map<std::string, float> &unit_crit)
{
    static std::unordered_set<IdString> hs; // handshake cells: the graph's sink cells and its nets' drivers
    if (hs.empty()) {
        for (auto &a : S.arcs) {
            hs.insert(a.sink);
            if (a.ni != nullptr && a.ni->driver.cell != nullptr)
                hs.insert(a.ni->driver.cell->name);
        }
    }
    // without a template, the data closure decides instead
    const std::unordered_set<IdString> *dcl = S.ok ? nullptr : &data_closure(ctx);
    // the cones: cell -> unit index; unit -> its line's criticality
    std::unordered_map<const CellInfo *, int> unit_of;
    std::vector<float> uc;
    std::unordered_map<std::string, int> uidx;
    for (auto &cp : ctx->cells) {
        const CellInfo *ci = cp.second.get();
        const std::string &cn = ci->name.str(ctx);
        if (cn.compare(0, 14, "bridge_i.udut.") != 0 || cn.find(".chain.g[") != std::string::npos ||
            cn.find(".lat.") != std::string::npos || (dcl == nullptr ? hs.count(ci->name) > 0 : !dcl->count(ci->name)))
            continue;
        std::string u = cn.substr(0, cn.find('.', 14));
        auto it = unit_crit.find(u);
        if (it == unit_crit.end() || it->second <= 0)
            continue;
        auto ins = uidx.emplace(u, int(uc.size()));
        if (ins.second)
            uc.push_back(it->second);
        unit_of[ci] = ins.first->second;
    }
    if (unit_of.empty())
        return 0;
    // the constant nets are not data: their "wire" is a tie, and their far-away drivers would set every cone's D
    const IdString gnd = ctx->id("$PACKER_GND_NET"), vcc = ctx->id("$PACKER_VCC_NET");
    auto is_const = [&](const NetInfo *ni) { return ni->name == gnd || ni->name == vcc || ni->driver.cell == nullptr; };
    auto in_cone = [&](const CellInfo *c, int u) {
        auto it = unit_of.find(c);
        return it != unit_of.end() && it->second == u;
    };
    // NEXTPNR_ASYNC_DPATH_JUDGE=1: a cell's delay as the judge charges it (corner_sdf.py's flow column: LUTs, DSPs at band
    // 0.288, CARRY4 and MUXF7 / F8 at SLOW_MAX; values read off a routed SDF of this chipdb) where nextpnr's own model is
    // off by type (CARRY4 / MUXF ~0.6x and DSP48E1 ~2-8x of the judge's); otherwise 0.6 x nextpnr's maximum delay
    static const bool judge = env_d("NEXTPNR_ASYNC_DPATH_JUDGE", 0) > 0;
    static const IdString t_carry = ctx->id("CARRY4"), t_mux = ctx->id("SELMUX2_1"), t_lut = ctx->id("SLICE_LUTX");
    auto cell_d = [&](const CellInfo *c, IdString from, IdString to) -> double {
        DelayInfo d;
        if (!ctx->getCellDelay(c, from, to, d))
            return -1;
        if (judge) {
            const std::string fs = from.str(ctx);
            if (c->type == t_lut)
                return 68;
            if (c->type == t_carry)
                return (fs == "CIN" || fs == "CI") ? 157 : 450;
            if (c->type == t_mux)
                return 260;
            if (c->type.str(ctx).find("DSP48") != std::string::npos)
                return (fs.compare(0, 4, "PCIN") == 0 || fs.compare(0, 4, "ACIN") == 0 || fs.compare(0, 4, "BCIN") == 0)
                           ? 612
                           : 1459;
        }
        return 0.6 * d.maxDelay();
    };
    // topological order of the cone cells (edges within one unit), Kahn
    std::unordered_map<const CellInfo *, int> indeg;
    for (auto &cu : unit_of) {
        const CellInfo *c = cu.first;
        int n = 0;
        for (auto &pp : c->ports)
            if (pp.second.type == PORT_IN && pp.second.net != nullptr && pp.second.net->driver.cell != nullptr &&
                in_cone(pp.second.net->driver.cell, cu.second))
                n++;
        indeg[c] = n;
    }
    std::vector<const CellInfo *> order, q;
    for (auto &d : indeg)
        if (d.second == 0)
            q.push_back(d.first);
    while (!q.empty()) {
        const CellInfo *c = q.back();
        q.pop_back();
        order.push_back(c);
        int u = unit_of.at(c);
        for (auto &pp : c->ports) {
            if (pp.second.type != PORT_OUT || pp.second.net == nullptr)
                continue;
            for (auto &usr : pp.second.net->users)
                if (usr.cell != nullptr && in_cone(usr.cell, u) && --indeg[usr.cell] == 0)
                    q.push_back(usr.cell);
        }
    }
    // (cells left with indegree > 0 sit on a combinational loop inside a cone: they keep arrival 0 / depth 0)
    auto wire = [&](const NetInfo *ni, size_t i) { return net_wire(ctx, ni, i, 0.288, 300); };
    std::unordered_map<const NetInfo *, double> arr; // arrival at a cone cell's output net (from the cone's inputs)
    auto user_index = [&](const NetInfo *ni, const CellInfo *c, IdString port) -> int {
        for (size_t i = 0; i < ni->users.size(); i++)
            if (ni->users.at(i).cell == c && ni->users.at(i).port == port)
                return int(i);
        return -1;
    };
    // NEXTPNR_ASYNC_DPATH_EN=1: a latch's enable is part of the data path the rule measures (rule A / A' launch at the
    // upstream link's C node: C node -> the latch's enable -> en->q -> the operator), so a cone input from a latch
    // starts at the enable's arrival, and the enable connection takes the path's criticality.  The enable is the
    // latch's input driven by a C node (a cell named *.ctl.u.u).
    struct LatchEn
    {
        NetInfo *net = nullptr;
        size_t idx = 0;
        IdString port;
    };
    static const bool en_on = true; // DPEN (tc/x36): always; was NEXTPNR_ASYNC_DPATH_EN
    std::unordered_map<const CellInfo *, LatchEn> latch_en;
    if (en_on) {
        for (auto &cp : ctx->cells) {
            const CellInfo *c = cp.second.get();
            const std::string &cn = c->name.str(ctx);
            if (cn.compare(0, 14, "bridge_i.udut.") != 0 || cn.find(".lat.") == std::string::npos)
                continue;
            for (auto &pp : c->ports) {
                NetInfo *n = pp.second.net;
                if (pp.second.type != PORT_IN || n == nullptr || n->driver.cell == nullptr)
                    continue;
                const std::string &dn = n->driver.cell->name.str(ctx);
                static const std::string ctl = ".ctl.u.u";
                if (dn.size() < ctl.size() || dn.compare(dn.size() - ctl.size(), ctl.size(), ctl) != 0)
                    continue;
                int i = user_index(n, c, pp.first);
                if (i >= 0)
                    latch_en[c] = LatchEn{n, size_t(i), pp.first};
                break;
            }
        }
    }
    static bool en_logged = false;
    if (en_on && !en_logged) {
        en_logged = true;
        int nl = 0;
        for (auto &cp : ctx->cells)
            nl += cp.second->name.str(ctx).find(".lat.") != std::string::npos && is_kernel(cp.second->name, ctx);
        log_info("async-dpath: latch enables in the data paths: %d of %d kernel latch cells have a C-node enable\n",
                 int(latch_en.size()), nl);
    }
    auto en_arr = [&](const CellInfo *l, IdString out_port) -> double {
        auto it = latch_en.find(l);
        if (it == latch_en.end())
            return 0;
        double cd = cell_d(l, it->second.port, out_port);
        return net_wire(ctx, it->second.net, it->second.idx, 0.288, 300) + std::max(0.0, cd);
    };
    auto src_arr = [&](const NetInfo *ni, int u) -> double {
        if (ni->driver.cell == nullptr)
            return 0;
        if (!in_cone(ni->driver.cell, u))
            return en_on ? en_arr(ni->driver.cell, ni->driver.port) : 0;
        auto it = arr.find(ni);
        return it == arr.end() ? 0 : it->second;
    };
    struct Pred
    {
        const NetInfo *in = nullptr;
        double w = 0, cd = 0;
    };
    std::unordered_map<const NetInfo *, Pred> pred; // the input that sets each cone output net's arrival (for the log)
    for (const CellInfo *c : order) {
        int u = unit_of.at(c);
        for (auto &op : c->ports) {
            if (op.second.type != PORT_OUT || op.second.net == nullptr)
                continue;
            double a = 0;
            Pred pr;
            for (auto &ip : c->ports) {
                if (ip.second.type != PORT_IN || ip.second.net == nullptr || is_const(ip.second.net))
                    continue;
                double cd = cell_d(c, ip.first, op.first);
                if (cd < 0)
                    continue;
                int i = user_index(ip.second.net, c, ip.first);
                if (i < 0)
                    continue;
                double w = wire(ip.second.net, i), t = src_arr(ip.second.net, u) + w + cd;
                if (t > a) {
                    a = t;
                    pr = Pred{ip.second.net, w, cd};
                }
            }
            arr[op.second.net] = a;
            pred[op.second.net] = pr;
        }
    }
    // depth: the longest path from a cone cell's output net to the cone's exits
    std::unordered_map<const NetInfo *, double> dep;
    auto tail = [&](const CellInfo *c, IdString in_port, int u) -> double {
        // from a cone cell's input pin through the cell to the exits
        double t = -1;
        for (auto &op : c->ports) {
            if (op.second.type != PORT_OUT || op.second.net == nullptr)
                continue;
            double cd = cell_d(c, in_port, op.first);
            if (cd < 0)
                continue;
            auto it = dep.find(op.second.net);
            t = std::max(t, cd + (it == dep.end() ? 0 : it->second));
        }
        return t < 0 ? 0 : t;
    };
    for (auto it = order.rbegin(); it != order.rend(); ++it) {
        const CellInfo *c = *it;
        int u = unit_of.at(c);
        for (auto &op : c->ports) {
            if (op.second.type != PORT_OUT || op.second.net == nullptr)
                continue;
            const NetInfo *ni = op.second.net;
            double d = 0;
            for (size_t i = 0; i < ni->users.size(); i++) {
                const CellInfo *sc = ni->users.at(i).cell;
                if (sc == nullptr)
                    continue;
                double w = wire(ni, i);
                d = std::max(d, w + (in_cone(sc, u) ? tail(sc, ni->users.at(i).port, u) : 0));
            }
            dep[ni] = d;
        }
    }
    // each connection touching a cone: its path through the cone, the unit's longest, the criticality
    struct Conn
    {
        NetInfo *ni;
        size_t i;
        int u;
        double path;
    };
    std::vector<Conn> conns;
    std::vector<double> D(uc.size(), 0);
    for (auto &np : ctx->nets) {
        NetInfo *ni = np.second.get();
        if (is_const(ni))
            continue;
        const CellInfo *dc = ni->driver.cell;
        int du = -1;
        if (dc != nullptr) {
            auto it = unit_of.find(dc);
            if (it != unit_of.end())
                du = it->second;
        }
        for (size_t i = 0; i < ni->users.size(); i++) {
            const CellInfo *sc = ni->users.at(i).cell;
            if (sc == nullptr)
                continue;
            auto it = unit_of.find(sc);
            int su = it == unit_of.end() ? -1 : it->second;
            int u = su >= 0 ? su : du; // into / inside a cone, else out of the driver's cone
            if (u < 0)
                continue;
            double path = src_arr(ni, u) + wire(ni, i) + (su == u ? tail(sc, ni->users.at(i).port, u) : 0);
            conns.push_back(Conn{ni, i, u, path});
            D[u] = std::max(D[u], path);
            if (en_on && su == u && dc != nullptr && du != u) {
                auto le = latch_en.find(dc);
                if (le != latch_en.end())
                    conns.push_back(Conn{le->second.net, le->second.idx, u, path});
            }
        }
    }
    // DPEN: a launching latch straight into another unit's latch (a mux's data latch .udat., or another link's .lat.;
    // no logic between) has no cone: its path is the enable's arrival, en->q and the one wire.  It belongs to the
    // capturing unit, whose line covers it (the rule's A row for that unit); the enable connection gets the same path.
    for (auto &le : latch_en) {
        const CellInfo *l = le.first;
        const std::string &ln = l->name.str(ctx);
        const std::string lu = ln.substr(0, ln.find('.', 14));
        for (auto &op : l->ports) {
            if (op.second.type != PORT_OUT || op.second.net == nullptr || is_const(op.second.net))
                continue;
            NetInfo *ni = op.second.net;
            const double a = en_arr(l, op.first);
            for (size_t i = 0; i < ni->users.size(); i++) {
                const CellInfo *sc = ni->users.at(i).cell;
                if (sc == nullptr || unit_of.count(sc))
                    continue;
                const std::string &sn = sc->name.str(ctx);
                if (sn.compare(0, 14, "bridge_i.udut.") != 0 ||
                    (sn.find(".lat.") == std::string::npos && sn.find(".udat.") == std::string::npos))
                    continue;
                const std::string su = sn.substr(0, sn.find('.', 14));
                if (su == lu)
                    continue;
                auto it = unit_crit.find(su);
                if (it == unit_crit.end() || it->second <= 0)
                    continue;
                auto ins = uidx.emplace(su, int(uc.size()));
                if (ins.second) {
                    uc.push_back(it->second);
                    D.push_back(0);
                }
                const int u = ins.first->second;
                const double path = a + wire(ni, i);
                conns.push_back(Conn{ni, i, u, path});
                conns.push_back(Conn{le.second.net, le.second.idx, u, path});
                D[u] = std::max(D[u], path);
            }
        }
    }
    static int dbg_calls = 0, dbg_routed = 0;
    const char *dlog = getenv("NEXTPNR_ASYNC_DPATH_LOG");
    bool routed_now = !conns.empty() && !conns.front().ni->wires.empty();
    bool dbg = dlog != nullptr && (dbg_calls++ < 2 || (atoi(dlog) >= 3 && routed_now && dbg_routed++ < 1));
    if (dbg) {
        if (routed_now)
            log_info("async-dpath: (routed delays)\n");
        std::vector<std::string> uname(uc.size());
        for (auto &e : uidx)
            uname[e.second] = e.first;
        std::vector<int> ncell(uc.size(), 0);
        for (auto &cu : unit_of)
            ncell[cu.second]++;
        for (size_t u = 0; u < uc.size(); u++) {
            std::vector<const Conn *> top;
            for (auto &c : conns)
                if (c.u == int(u))
                    top.push_back(&c);
            std::sort(top.begin(), top.end(), [](const Conn *a, const Conn *b) { return a->path > b->path; });
            log_info("async-dpath: %s: line crit %.2f, %d cone cells, %d connections, D %.0f ps; top: %s -> %s (%.0f)%s\n",
                     uname[u].c_str() + 14, uc[u], ncell[u], int(top.size()), D[u],
                     top.empty() ? "-" : top[0]->ni->name.c_str(ctx),
                     top.empty() ? "-" : top[0]->ni->users.at(top[0]->i).cell->name.c_str(ctx),
                     top.empty() ? 0.0 : top[0]->path,
                     top.size() > 1 ? stringf(", next %.0f", top[1]->path).c_str() : "");
            // NEXTPNR_ASYNC_DPATH_LOG=3: the top path, hop by hop, back from its last connection
            if (!top.empty() && atoi(getenv("NEXTPNR_ASYNC_DPATH_LOG")) >= 3) {
                // forward: from the top connection's sink along the deepest outputs to the cone's exit
                {
                    const NetInfo *fn = top[0]->ni;
                    size_t fi = top[0]->i;
                    for (int hop = 0; hop < 64; hop++) {
                        const CellInfo *c = fn->users.at(fi).cell;
                        IdString ip = fn->users.at(fi).port;
                        if (!in_cone(c, int(u))) {
                            log_info("async-dpath:   fwd  exit into %s (%s)\n", c->name.c_str(ctx) + 14, c->type.c_str(ctx));
                            break;
                        }
                        const NetInfo *bo = nullptr;
                        double best = -1, bcd = 0;
                        for (auto &op : c->ports) {
                            if (op.second.type != PORT_OUT || op.second.net == nullptr)
                                continue;
                            double cd = cell_d(c, ip, op.first);
                            if (cd < 0)
                                continue;
                            auto it = dep.find(op.second.net);
                            double t = cd + (it == dep.end() ? 0 : it->second);
                            if (t > best) {
                                best = t;
                                bo = op.second.net;
                                bcd = cd;
                            }
                        }
                        if (bo == nullptr)
                            break;
                        size_t bi = 0;
                        double bw = -1, bt = -1;
                        for (size_t k = 0; k < bo->users.size(); k++) {
                            const CellInfo *sc = bo->users.at(k).cell;
                            if (sc == nullptr)
                                continue;
                            double w = wire(bo, k);
                            double t = w + (in_cone(sc, int(u)) ? tail(sc, bo->users.at(k).port, int(u)) : 0);
                            if (t > bt) {
                                bt = t;
                                bi = k;
                                bw = w;
                            }
                        }
                        log_info("async-dpath:   fwd  cell %4.0f %s (%s); wire %4.0f\n", bcd, c->name.c_str(ctx) + 14,
                                 c->type.c_str(ctx), bw);
                        fn = bo;
                        fi = bi;
                    }
                }
                const NetInfo *n = top[0]->ni;
                log_info("async-dpath:   end  wire %4.0f into %s\n", wire(n, top[0]->i),
                         n->users.at(top[0]->i).cell->name.c_str(ctx) + 14);
                for (int hop = 0; hop < 64 && n != nullptr; hop++) {
                    auto it = pred.find(n);
                    const CellInfo *dcell = n->driver.cell;
                    if (it == pred.end() || it->second.in == nullptr) {
                        log_info("async-dpath:   from %s (%s), arrival %.0f\n",
                                 dcell ? dcell->name.c_str(ctx) + 14 : "-", dcell ? dcell->type.c_str(ctx) : "-",
                                 dcell ? src_arr(n, int(u)) : 0.0);
                        break;
                    }
                    log_info("async-dpath:   cell %4.0f %s (%s); wire %4.0f from net %s\n", it->second.cd,
                             dcell ? dcell->name.c_str(ctx) + 14 : "-", dcell ? dcell->type.c_str(ctx) : "-",
                             it->second.w, it->second.in->name.c_str(ctx));
                    n = it->second.in;
                }
            }
        }
    }
    int nset = 0;
    for (auto &c : conns) {
        if (D[c.u] <= 0)
            continue;
        double slack = D[c.u] - c.path;
        float cr = float(S.dpath_k * uc[c.u] * std::max(0.0, 1.0 - slack / (0.25 * D[c.u])));
        if (cr <= 0)
            continue;
        auto &nc = (*net_crit)[c.ni->name];
        if (nc.criticality.size() != c.ni->users.size())
            nc.criticality.resize(c.ni->users.size(), 0.0f);
        if (cr > nc.criticality.at(c.i)) {
            nc.criticality.at(c.i) = std::min(cr, 1.0f);
            nset++;
        }
    }
    return nset;
}

// the units (first-level kernel instances) that own a delay line
const std::vector<std::string> &line_units(Context *ctx)
{
    static std::vector<std::string> v;
    static bool done = false;
    if (done)
        return v;
    done = true;
    std::unordered_set<std::string> seen;
    for (auto &cp : ctx->cells) {
        const std::string &cn = cp.second->name.str(ctx);
        if (cn.compare(0, 14, "bridge_i.udut.") != 0 || cn.find(".chain.g[") == std::string::npos)
            continue;
        std::string u = cn.substr(0, cn.find('.', 14));
        if (seen.insert(u).second)
            v.push_back(u);
    }
    return v;
}

// template-free DPATH (NEXTPNR_ASYNC_DPATH=k NEXTPNR_ASYNC_DPATH_ALL=c, no NEXTPNR_ASYNC_GRAPH): with no event graph
// there is no cycle to say which lines matter, so every line's data cone is timed and the connections on the path
// that sets its length get k x c x the slack term.  In the flow a line is sized to its data, so this is the period's
// (or a call's latency's) share that the data sets, on kernels the event graph cannot time (no steady state).
bool tf_criticalities(Context *ctx, NetCriticalityMap *net_crit)
{
    static int calls = 0;
    calls++;
    if (S.dpath_k <= 0) {
        S.dpath_k = kDpathK;
        S.dpath_all = kDpathAll;
        S.keep_sta = env_d("NEXTPNR_ASYNC_KEEP_STA", 0) != 0;
    }
    if (!S.keep_sta) {
        for (auto &n : ctx->nets) {
            NetInfo *ni = n.second.get();
            if (ni->driver.cell == nullptr || !is_kernel(ni->driver.cell->name, ctx))
                continue;
            auto &nc = (*net_crit)[n.first];
            nc.criticality.assign(ni->users.size(), 0.0f);
            if (nc.slack.size() != ni->users.size())
                nc.slack.assign(ni->users.size(), 0);
        }
    }
    // c = 0.95 (adopted with flow v16 as NEXTPNR_ASYNC_CTRL=0.95; a constant since a17): every handshake connection (a kernel net whose driver is not data: not in the data
    // closure, not a latch, not a memory or DSP port) gets criticality c.  Without a template nothing says which
    // handshake arcs are on the critical cycle; the falling edges and the acknowledges are on it in every iteration and
    // no line is sized against them (test_stdint's DPATH route: 26 % of the cycle is falling edges), so a uniform weight
    // on all of them is the template-free stand-in for the cycle's own criticality.
    static const double ctrl_c = kCtrlC;
    int nctrl = 0;
    if (ctrl_c > 0) {
        const auto &dcl = data_closure(ctx);
        const IdString gnd = ctx->id("$PACKER_GND_NET"), vcc = ctx->id("$PACKER_VCC_NET");
        for (auto &n : ctx->nets) {
            NetInfo *ni = n.second.get();
            const CellInfo *d = ni->driver.cell;
            if (d == nullptr || ni->name == gnd || ni->name == vcc || !is_kernel(d->name, ctx) || dcl.count(d->name))
                continue;
            const std::string &dn = d->name.str(ctx);
            const std::string ty = d->type.str(ctx);
            if (dn.find(".lat.") != std::string::npos || ty.find("RAMB") != std::string::npos ||
                ty.find("DSP") != std::string::npos)
                continue;
            auto &nc = (*net_crit)[n.first];
            if (nc.criticality.size() != ni->users.size())
                nc.criticality.assign(ni->users.size(), 0.0f);
            if (nc.slack.size() != ni->users.size())
                nc.slack.assign(ni->users.size(), 0);
            // DPEN: a C node's connections into latches (the latch enables) are data paths, not handshake: rule A / A'
            // launch at the C node, so data_path_crit gives each enable its own path's criticality instead of one
            // uniform weight on the whole bank (with it, the placer cannot tell the latch that sets a line's length from
            // the 30-60 others on the same net)
            static const std::string ctl_sfx = ".ctl.u.u";
            const bool from_c = dn.size() >= ctl_sfx.size() && dn.compare(dn.size() - ctl_sfx.size(), ctl_sfx.size(), ctl_sfx) == 0;
            for (size_t i = 0; i < ni->users.size(); i++)
                if (ni->users[i].cell != nullptr && is_kernel(ni->users[i].cell->name, ctx)) {
                    if (from_c && ni->users[i].cell->name.str(ctx).find(".lat.") != std::string::npos)
                        continue;
                    nc.criticality[i] = std::max(nc.criticality[i], float(ctrl_c));
                    nctrl++;
                }
        }
    }
    std::unordered_map<std::string, float> unit_crit;
    for (auto &u : line_units(ctx))
        unit_crit[u] = float(S.dpath_all);
    int pset = data_path_crit(ctx, net_crit, unit_crit);
    if (calls <= 3 || (calls % 10) == 0)
        log_info("async-dpath: template-free: call %d: %d units with a delay line, data closure %d cells, %d "
                 "data-path connections at %.2f x %.2f, %d handshake connections at %.2f\n",
                 calls, int(unit_crit.size()), int(data_closure(ctx).size()), pset, S.dpath_k, S.dpath_all, nctrl,
                 ctrl_c);
    return true;
}

} // namespace

bool async_timing_requested()
{
    const char *f = getenv("NEXTPNR_ASYNC_GRAPH");
    return (f != nullptr && *f) || tf_on();
}

// NEXTPNR_DIRECT=1: the CLB's direct pips.  Each switch tile has 144 pips LOGIC_OUTS -> IMUX: every LUT / mux / flop
// output of a CLB reaches six LUT input pins of the same CLB through one switch-tile pip, where any other connection
// leaves the tile and comes back (NL1BEG -> FAN_ALT -> FAN_BOUNCE -> IMUX).  The judge (prjxray SDF, flow column, LUT ->
// LUT hops inside one CLB of test_stdint s1's route, npnr/tools/lut_hops.py): through a direct pip into physical A6
// ~100 ps, A5 ~160, A4 ~230, A3 ~265, A2 ~390, A1 ~400; without one ~270-330 in the CLB, ~440 one CLB away.
// direct_hops(bel, pin): the (sink LUT bel, logical pin, physical pin) a cell output reaches that way: a search from the
// output's bel pin wire through the site's exit pips, one LOGIC_OUTS -> IMUX pip, the site entry and the LUT's
// permutation pips (physical pin A_i -> logical pin; A6 has none: physical A6 is logical A6).
static const double direct_ps1[6] = {400, 390, 265, 230, 160, 100};
// NEXTPNR_EST2=1: the judge's own means over 61 local flow routes (kernel LUT inputs entered through a direct pip,
// ~38k connections, flow column at band 0.288; fanout moves them ~3 ps a doubling): A1 462 .. A6 126
static const double direct_ps2[6] = {462, 407, 321, 250, 184, 126};
bool est2_on()
{
    static const bool on = env_d("NEXTPNR_EST2", 0) > 0;
    return on;
}
static const double *const direct_ps = est2_on() ? direct_ps2 : direct_ps1;
bool direct_on()
{
    static const bool on = env_d("NEXTPNR_DIRECT", 0) > 0;
    return on;
}
const std::vector<DirectHop> &direct_hops(const Context *ctx, BelId src, IdString src_pin)
{
    static std::unordered_map<uint64_t, std::vector<DirectHop>> cache;
    uint64_t key = (uint64_t(uint32_t(src.tile)) << 40) ^ (uint64_t(uint32_t(src.index)) << 20) ^ uint64_t(src_pin.index);
    auto it = cache.find(key);
    if (it != cache.end())
        return it->second;
    auto &out = cache[key];
    WireId w0 = ctx->getBelPinWire(src, src_pin);
    if (w0 == WireId())
        return out;
    auto record = [&](WireId w, int phys) {
        for (auto bp : ctx->getWireBelPins(w)) {
            if (ctx->getBelType(bp.bel) != id_SLICE_LUTX)
                continue;
            const std::string pn = bp.pin.str(ctx);
            if (pn.size() != 2 || pn[0] != 'A' || pn[1] < '1' || pn[1] > '6')
                continue;
            int ph = phys >= 0 ? phys : pn[1] - '1';
            bool dup = false;
            for (auto &h : out)
                if (h.bel == bp.bel && h.pin == bp.pin) {
                    if (direct_ps[ph] < direct_ps[h.phys])
                        h.phys = ph;
                    dup = true;
                }
            if (!dup)
                out.push_back(DirectHop{bp.bel, bp.pin, ph});
        }
    };
    struct St
    {
        WireId w;
        bool used;
    };
    std::vector<St> q{{w0, false}};
    static int dbg_left = int(env_d("NEXTPNR_DIRECT_DEBUG", 0));
    bool dbg = dbg_left > 0;
    if (dbg) {
        dbg_left--;
        log_info("direct: search from %s pin %s (wire %s, intent %s)\n", ctx->getBelName(src).c_str(ctx),
                 src_pin.c_str(ctx), ctx->getWireName(w0).c_str(ctx), IdString(ctx->wireIntent(w0)).c_str(ctx));
    }
    std::unordered_set<std::string> seen;
    auto wkey = [](WireId w, bool u) { return std::to_string(w.tile) + "/" + std::to_string(w.index) + (u ? "u" : "n"); };
    seen.insert(wkey(w0, false));
    for (size_t qi = 0; qi < q.size() && q.size() < 20000; qi++) {
        St st = q[qi];
        if (st.used)
            record(st.w, -1);
        for (PipId p : ctx->getPipsDownhill(st.w)) {
            const auto &pd = ctx->locInfo(p).pip_data[p.index];
            WireId dw = ctx->getPipDstWire(p);
            bool used = st.used;
            if (dbg && qi < 40)
                log_info("direct:   [%d%s] %s -> %s flags %d intents %s -> %s\n", int(qi), st.used ? " used" : "",
                         ctx->getWireName(st.w).c_str(ctx), ctx->getWireName(dw).c_str(ctx), int(pd.flags),
                         IdString(ctx->wireIntent(st.w)).c_str(ctx), IdString(ctx->wireIntent(dw)).c_str(ctx));
            if (pd.flags == PIP_TILE_ROUTING) {
                // the CLB's output into its switch tile (OUTPUT -> OUTBOUND, LOGIC_OUTS), one switch pip from LOGIC_OUTS
                // straight to an IMUX (PINFEED), and the IMUX into the CLB; nothing else
                // (debug: NEXTPNR_DIRECT_DEBUG=-1 follows every tile pip for two steps after LOGIC_OUTS, to read the intents)
                int si = ctx->wireIntent(st.w), di = ctx->wireIntent(dw);
                static const int i_outbound = ctx->id("OUTBOUND").index, i_output = ctx->id("OUTPUT").index,
                                 i_pinfeed = ctx->id("PINFEED").index;
                if (!used && si == i_output && di == i_outbound) {
                } else if (!used && si == i_outbound && di == i_pinfeed) {
                    used = true;
                } else if (used && si == i_pinfeed) {
                } else {
                    if (dbg && qi < 40)
                        log_info("direct:     (not followed)\n");
                    continue;
                }
            } else if (pd.flags == PIP_LUT_PERMUTATION) {
                if (used)
                    record(dw, (pd.extra_data >> 4) & 0xF);
                continue;
            } else if (pd.flags != PIP_SITE_ENTRY && pd.flags != PIP_SITE_EXIT && pd.flags != PIP_SITE_INTERNAL) {
                continue;
            }
            if (!seen.insert(wkey(dw, used)).second)
                continue;
            q.push_back(St{dw, used});
        }
    }
    if (dbg) {
        log_info("direct: %d wires searched, %d LUT pins reached\n", int(q.size()), int(out.size()));
        for (auto &h : out)
            log_info("direct:   -> %s pin %s physical A%d\n", ctx->getBelName(h.bel).c_str(ctx), h.pin.c_str(ctx),
                     h.phys + 1);
    }
    return out;
}
// the judge's delay of the connection (net, user) through a direct pip into the pin it is on, or -1 if it has none
double direct_delay(const Context *ctx, const NetInfo *ni, const PortRef &usr)
{
    const CellInfo *dc = ni->driver.cell, *sc = usr.cell;
    if (dc == nullptr || sc == nullptr || dc->bel == BelId() || sc->bel == BelId() || sc->type != id_SLICE_LUTX)
        return -1;
    if (dc->bel.tile != sc->bel.tile)
        return -1;
    double best = -1;
    for (auto &h : direct_hops(ctx, dc->bel, ni->driver.port))
        if (h.bel == sc->bel && h.pin == usr.port && (best < 0 || direct_ps[h.phys] < best))
            best = direct_ps[h.phys];
    return best;
}
// after routing (NEXTPNR_DIRECT): of the LUT -> LUT connections whose driver reaches the pin they are on through a direct
// pip, how many the router put on it (the route into the sink: one switch pip OUTBOUND -> PINFEED and no other)
void direct_report(Context *ctx)
{
    if (!direct_on())
        return;
    NetCriticalityMap crit;
    get_criticalities(ctx, &crit);
    static const int i_outbound = ctx->id("OUTBOUND").index, i_output = ctx->id("OUTPUT").index,
                     i_pinfeed = ctx->id("PINFEED").index;
    int poss[2] = {0, 0}, real[2] = {0, 0}, a6[2] = {0, 0};
    for (auto &np : ctx->nets) {
        NetInfo *ni = np.second.get();
        if (ni->wires.empty() || ni->driver.cell == nullptr)
            continue;
        auto fc = crit.find(ni->name);
        for (size_t i = 0; i < ni->users.size(); i++) {
            const PortRef &u = ni->users.at(i);
            if (direct_delay(ctx, ni, u) < 0)
                continue;
            int k = (fc != crit.end() && i < fc->second.criticality.size() && fc->second.criticality.at(i) >= 0.5) ? 1 : 0;
            poss[k]++;
            a6[k] += u.port == id_A6;
            WireId w = ctx->getNetinfoSinkWire(ni, u);
            bool direct = false, other = false;
            for (int hop = 0; hop < 64 && w != WireId() && ni->wires.count(w); hop++) {
                PipId p = ni->wires.at(w).pip;
                if (p == PipId())
                    break;
                const auto &pd = ctx->locInfo(p).pip_data[p.index];
                if (pd.flags == PIP_TILE_ROUTING) {
                    int si = ctx->wireIntent(ctx->getPipSrcWire(p)), di = ctx->wireIntent(ctx->getPipDstWire(p));
                    if (si == i_outbound && di == i_pinfeed)
                        direct = true;
                    else if (!(si == i_output && di == i_outbound) && si != i_pinfeed)
                        other = true;
                }
                w = ctx->getPipSrcWire(p);
            }
            real[k] += direct && !other;
        }
    }
    log_info("direct pips after routing: critical (>= 0.5) LUT connections that can take one: %d (%d on A6), on one: "
             "%d; the rest: %d can, %d do\n", poss[1], a6[1], real[1], poss[0], real[0]);
}

// for the A6 pass: the judge's delay of a direct pip from the net's driver into physical A6 of the LUT at sink_bel (-1 if
// none), and into the best of physical A1-A5 reaching logical pin `as` (-1 if none)
double direct_delay_to(const Context *ctx, const NetInfo *ni, BelId sink_bel, IdString as)
{
    const CellInfo *dc = ni->driver.cell;
    if (dc == nullptr || dc->bel == BelId() || sink_bel == BelId() || dc->bel.tile != sink_bel.tile)
        return -1;
    double best = -1;
    for (auto &h : direct_hops(ctx, dc->bel, ni->driver.port))
        if (h.bel == sink_bel && h.pin == as && (best < 0 || direct_ps[h.phys] < best))
            best = direct_ps[h.phys];
    return best;
}

double async_wire_estimate(const Context *ctx, const NetInfo *ni, const PortRef &usr, double band, bool allow_direct)
{
    const CellInfo *dc = ni->driver.cell, *sc = usr.cell;
    if (dc == nullptr || sc == nullptr || dc->bel == BelId() || sc->bel == BelId())
        return -1;
    double dd = -1;
    if (allow_direct && direct_on()) {
        dd = direct_delay(ctx, ni, usr);
        if (dd >= 0 && !est2_on())
            return dd;
    }
    int x0, y0, x1, y1;
    if (est2_on() && slice_xy(ctx, dc->bel, x0, y0) && slice_xy(ctx, sc->bel, x1, y1)) {
        // NEXTPNR_EST2=1: refitted on the judge's wire of ~105k kernel LUT inputs NOT entered through a direct pip, 61
        // local flow routes made with pin delays + A6 (+ DIRECT), least squares, rms 147 ps (the fit below: 174 on the
        // same data). A same-slice hop without a direct pip bounces out of the CLB and back, onto whatever pin is left:
        // the judge's mean 499 ps, where the fit below says 344 -- cheaper than a hop one row away (440). The cheaper of
        // this and the direct pip (the router can take either).
        double dx = std::abs(x0 / 2 - x1 / 2), dy = std::abs(y0 - y1);
        double ss = (x0 == x1 && y0 == y1) ? 1 : 0;
        double sc2 = (ss == 0 && x0 / 2 == x1 / 2 && y0 == y1) ? 1 : 0;
        double lf = std::log2(std::max<size_t>(1, ni->users.size()));
        double e = 306.1 + 93.8 * ss + 9.1 * sc2 + 74.7 * dx + 26.0 * dy + 10.0 * std::min(dy, 3.0) -
                   33.0 * std::min(dx, 2.0) + 49.1 * lf + 616.7 * (band - 0.288);
        e = std::max(150.0, e);
        return dd >= 0 ? std::min(dd, e) : e;
    }
    if (slice_xy(ctx, dc->bel, x0, y0) && slice_xy(ctx, sc->bel, x1, y1)) {
        // fitted on the event graph's own arcs of v14 binary_search s1 (541 control connections, r 0.848, rms 105 ps):
        // ~350 ps in one CLB at the flow column, ~49 ps per row for the first three and 16 after, ~71 per CLB column
        // for the first two and 46 after; a fit over every connection is ruled by harness nets and reads short hops
        // long
        double dx = std::abs(x0 / 2 - x1 / 2), dy = std::abs(y0 - y1);
        double same = (x0 == x1 && y0 == y1) ? 1 : 0;
        double lf = std::log2(std::max<size_t>(1, ni->users.size()));
        double e = 172.7 + 45.6 * dx + 16.1 * dy + 33.0 * std::min(dy, 3.0) + 25.7 * std::min(dx, 2.0) - 47.7 * same +
                   20.3 * lf + 616.7 * band;
        return std::max(150.0, e);
    }
    return from_npnr(ctx->predictDelayNative(ni, usr), band);
}

double async_period(Context *ctx, const char *stage)
{
    if (!load(ctx))
        return -1;
    evaluate(ctx);
    double wire = 0, cell = 0;
    for (int e : S.cyc) {
        cell += S.arcs[e].cell;
        wire += S.w[e] - S.arcs[e].cell;
    }
    int ncrit = 0;
    for (double c : S.crit)
        ncrit += c > 0.5;
    log_info("async-timing: %s: period %.0f ps (template %.0f), critical cycle %d arcs (wire %.0f, cells %.0f), "
             "%d arcs above criticality 0.5\n",
             stage, S.lam, S.P0, int(S.cyc.size()), wire, cell, ncrit);
    // NEXTPNR_ASYNC_ARCDUMP=prefix (debug): every mapped arc to prefix.<stage>.tsv: arc, tokens, cell, the wire this
    // evaluation used (routed when the sink is routed), the placement estimate at the same placement (direct pips
    // included when NEXTPNR_DIRECT), its criticality, on the critical cycle or not, driver / sink cells, bels, ports
    if (const char *pre = getenv("NEXTPNR_ASYNC_ARCDUMP")) {
        std::string st(stage);
        for (auto &ch : st)
            if (!isalnum((unsigned char)ch))
                ch = '_';
        std::string fn = std::string(pre) + "." + st + ".tsv";
        FILE *f = fopen(fn.c_str(), "w");
        if (f != nullptr) {
            std::vector<char> oncyc(S.arcs.size(), 0);
            for (int e : S.cyc)
                oncyc[e] = 1;
            fprintf(f, "arc\tu\tv\ttok\tcell\twire\test\tcrit\tcyc\tdriver\tsink\tdrv_bel\tsink_bel\tport\n");
            for (size_t e = 0; e < S.arcs.size(); e++) {
                const auto &a = S.arcs[e];
                if (a.ni == nullptr || a.users.empty())
                    continue;
                double est = -1;
                std::string port;
                for (size_t u : a.users) {
                    const PortRef &usr = a.ni->users.at(u);
                    est = std::max(est, async_wire_estimate(ctx, a.ni, usr, a.band));
                    port += (port.empty() ? "" : ",") + std::string(usr.port.c_str(ctx));
                }
                const CellInfo *dc = a.ni->driver.cell;
                const CellInfo *sc = a.ni->users.at(a.users.front()).cell;
                fprintf(f, "%d\t%d\t%d\t%d\t%.0f\t%.0f\t%.0f\t%.3f\t%d\t%s\t%s\t%s\t%s\t%s\n", int(e), a.u, a.v, a.o,
                        a.cell, S.w[e] - a.cell, est, S.crit[e], int(oncyc[e]), dc ? dc->name.c_str(ctx) : "-",
                        sc ? sc->name.c_str(ctx) : "-",
                        (dc && dc->bel != BelId()) ? ctx->getBelName(dc->bel).c_str(ctx) : "-",
                        (sc && sc->bel != BelId()) ? ctx->getBelName(sc->bel).c_str(ctx) : "-", port.c_str());
            }
            fclose(f);
            log_info("async-timing: %s: arcs written to %s\n", stage, fn.c_str());
        }
    }
    return S.lam;
}

bool async_criticalities(Context *ctx, NetCriticalityMap *net_crit)
{
    if (!load(ctx))
        return tf_on() ? tf_criticalities(ctx, net_crit) : false;
    evaluate(ctx);
    S.calls++;
    // kernel nets: the graph's criticality replaces the analyser's (it cut every ring)
    if (!S.keep_sta) {
        for (auto &n : ctx->nets) {
            NetInfo *ni = n.second.get();
            if (ni->driver.cell == nullptr || !is_kernel(ni->driver.cell->name, ctx))
                continue;
            auto &nc = (*net_crit)[n.first];
            nc.criticality.assign(ni->users.size(), 0.0f);
            if (nc.slack.size() != ni->users.size())
                nc.slack.assign(ni->users.size(), 0);
        }
    }
    int set = 0;
    std::unordered_map<std::string, float> unit_crit; // a matched delay's unit -> its arcs' largest criticality
    for (size_t e = 0; e < S.arcs.size(); e++) {
        auto &a = S.arcs[e];
        if (a.ni == nullptr)
            continue;
        auto &nc = (*net_crit)[a.ni->name];
        if (nc.criticality.size() != a.ni->users.size())
            nc.criticality.resize(a.ni->users.size(), 0.0f);
        if (nc.slack.size() != a.ni->users.size())
            nc.slack.resize(a.ni->users.size(), 0);
        float c = float(S.crit[e]);
        float cc = S.absorbed[e] ? c * float(S.rdisc) : c;
        for (size_t u : a.users) {
            if (cc > nc.criticality.at(u)) {
                nc.criticality.at(u) = cc;
                set++;
            }
        }
        if ((S.data_k > 0 || S.dpath_k > 0) && c > 0) {
            const std::string &cn = a.sink.str(ctx);
            size_t p = cn.find(".chain.g[");
            if (p != std::string::npos && cn.compare(0, 14, "bridge_i.udut.") == 0) {
                size_t q = cn.find('.', 14);
                std::string unit = cn.substr(0, q);
                unit_crit[unit] = std::max(unit_crit[unit], c);
            }
        }
    }
    int dset = 0;
    if (S.data_k > 0 && !unit_crit.empty()) {
        for (auto &n : ctx->nets) {
            NetInfo *ni = n.second.get();
            if (ni->driver.cell == nullptr || !is_kernel(ni->driver.cell->name, ctx))
                continue;
            auto &nc = (*net_crit)[n.first];
            if (nc.criticality.size() != ni->users.size())
                nc.criticality.resize(ni->users.size(), 0.0f);
            // the unit a non-delay kernel cell belongs to, and that unit's delay criticality (0 if none)
            auto unit_of = [&](const CellInfo *c) -> float {
                if (c == nullptr)
                    return 0;
                const std::string &cn = c->name.str(ctx);
                if (cn.compare(0, 14, "bridge_i.udut.") != 0 || cn.find(".chain.g[") != std::string::npos)
                    return 0;
                auto it = unit_crit.find(cn.substr(0, cn.find('.', 14)));
                return it == unit_crit.end() ? 0 : it->second;
            };
            float dc = unit_of(ni->driver.cell);
            for (size_t i = 0; i < ni->users.size(); i++) {
                const CellInfo *sc = ni->users.at(i).cell;
                if (sc == nullptr)
                    continue;
                float uc = std::max(dc, unit_of(sc));
                if (uc <= 0)
                    continue;
                float c = float(S.data_k) * uc;
                if (c > nc.criticality.at(i)) {
                    nc.criticality.at(i) = c;
                    dset++;
                }
            }
        }
    }
    if (S.dpath_k > 0 && S.dpath_all > 0)
        for (auto &u : line_units(ctx))
            unit_crit[u] = std::max(unit_crit[u], float(S.dpath_all));
    int pset = 0;
    if (S.dpath_k > 0 && !unit_crit.empty())
        pset = data_path_crit(ctx, net_crit, unit_crit);
    if (S.calls <= 3 || (S.calls % 10) == 0) {
        int ncrit = 0;
        for (double c : S.crit)
            ncrit += c > 0.5;
        log_info("async-timing: call %d: period %.0f ps, %d of %d arcs above criticality 0.5, %d connections set%s%s\n",
                 S.calls, S.lam, ncrit, int(S.arcs.size()), set,
                 S.data_k > 0 ? stringf(", %d data connections", dset).c_str() : "",
                 S.dpath_k > 0 ? stringf(", %d data-path connections", pset).c_str() : "");
    }
    return true;
}


// ---------------------------------------------------------------------------------------------------------------------
// async_refine: a cycle-time detailed placement (NEXTPNR_ASYNC_REFINE=rounds).
namespace {

struct RefineCtx
{
    Context *ctx;
    std::vector<std::vector<int>> cell_arcs_v; // per candidate index
    std::unordered_map<IdString, std::vector<int>> arcs_of; // cell name -> arcs it is an end of
    std::vector<double> c2;                                 // per arc: crit^2 at the round's start
    double c2sum = 0;
    double mu = 1.0, nu = 2.0;
};

bool movable(const CellInfo *c)
{
    return c != nullptr && c->bel != BelId() && c->belStrength < STRENGTH_STRONG && c->constr_parent == nullptr &&
           c->constr_children.empty();
}

double arc_weight(Context *ctx, const AArc &a)
{
    if (a.ni == nullptr || a.users.empty())
        return a.cell + a.wire0;
    double mx = -1;
    for (size_t u : a.users)
        mx = std::max(mx, net_wire(ctx, a.ni, u, a.band, a.wire0));
    return a.cell + mx;
}

int net_hpwl(Context *ctx, const NetInfo *ni)
{
    if (ni == nullptr || ni->driver.cell == nullptr || ni->driver.cell->bel == BelId() || ni->users.size() > 64)
        return 0;
    Loc l = ctx->getBelLocation(ni->driver.cell->bel);
    int x0 = l.x, x1 = l.x, y0 = l.y, y1 = l.y;
    for (auto &u : ni->users) {
        if (u.cell == nullptr || u.cell->bel == BelId())
            continue;
        Loc k = ctx->getBelLocation(u.cell->bel);
        x0 = std::min(x0, k.x), x1 = std::max(x1, k.x), y0 = std::min(y0, k.y), y1 = std::max(y1, k.y);
    }
    return (x1 - x0) + (y1 - y0);
}

int cells_hpwl(Context *ctx, CellInfo *a, CellInfo *b)
{
    std::unordered_map<IdString, NetInfo *> nets;
    for (CellInfo *c : {a, b}) {
        if (c == nullptr)
            continue;
        for (auto &p : c->ports)
            if (p.second.net != nullptr)
                nets[p.second.net->name] = p.second.net;
    }
    int h = 0;
    for (auto &n : nets)
        h += net_hpwl(ctx, n.second);
    return h;
}

} // namespace

void async_refine(Context *ctx)
{
    int rounds = int(env_d("NEXTPNR_ASYNC_REFINE", 0));
    if (rounds <= 0 || !load(ctx))
        return;
    int radius = int(env_d("NEXTPNR_ASYNC_REFINE_RADIUS", 3));
    int max_cells = int(env_d("NEXTPNR_ASYNC_REFINE_CELLS", 300));
    double nu = env_d("NEXTPNR_ASYNC_REFINE_WL", 2.0);
    // slice bels by type and (CLB column, row)
    std::unordered_map<IdString, std::unordered_map<int64_t, std::vector<BelId>>> grid;
    for (auto bel : ctx->getBels()) {
        int x, y;
        if (slice_xy(ctx, bel, x, y))
            grid[ctx->getBelType(bel)][(int64_t(x / 2) << 20) | y].push_back(bel);
    }
    evaluate(ctx);
    double lam_first = S.lam;
    log_info("async-refine: start: period %.0f ps; %d rounds, radius %d, up to %d cells per round\n", S.lam, rounds,
             radius, max_cells);
    int total_moves = 0;
    for (int round = 0; round < rounds; round++) {
        evaluate(ctx);
        double lam0 = S.lam;
        std::vector<int> cyc0 = S.cyc;
        size_t m = S.arcs.size();
        std::vector<double> c2(m), w = S.w;
        double c2sum = 0;
        for (size_t e = 0; e < m; e++) {
            c2[e] = S.crit[e] * S.crit[e];
            c2sum += c2[e];
        }
        if (c2sum <= 0)
            break;
        // arcs per cell (as the sink, or as the driver of the arc's net)
        std::unordered_map<CellInfo *, std::vector<int>> cell_arcs;
        for (size_t e = 0; e < m; e++) {
            auto &a = S.arcs[e];
            if (a.ni == nullptr)
                continue;
            if (a.ni->driver.cell != nullptr)
                cell_arcs[a.ni->driver.cell].push_back(int(e));
            for (size_t u : a.users)
                cell_arcs[a.ni->users.at(u).cell].push_back(int(e));
        }
        // candidates: movable cells by their arcs' criticality-weighted delay
        std::vector<std::pair<double, CellInfo *>> cand;
        for (auto &ca : cell_arcs) {
            if (!movable(ca.first))
                continue;
            double sc = 0;
            for (int e : ca.second)
                sc += c2[e] * w[e];
            if (sc > 0)
                cand.emplace_back(-sc, ca.first);
        }
        std::sort(cand.begin(), cand.end(),
                  [](const std::pair<double, CellInfo *> &a, const std::pair<double, CellInfo *> &b) {
                      return a.first < b.first || (a.first == b.first && a.second->name < b.second->name);
                  });
        if (int(cand.size()) > max_cells)
            cand.resize(max_cells);
        double soft = 0;
        for (size_t e = 0; e < m; e++)
            soft += c2[e] * w[e];
        auto objective = [&](double lam, double soft_sum) { return lam + soft_sum / c2sum; };
        double cur_lam = lam0, cur_soft = soft;
        std::vector<int> cur_cyc = cyc0;
        std::vector<double> d;
        int moves = 0, tried = 0;
        for (auto &cc : cand) {
            CellInfo *cell = cc.second;
            if (!movable(cell))
                continue;
            auto &arcs = cell_arcs[cell];
            // the criticality-weighted position of the other ends
            double sx = 0, sy = 0, sw = 0;
            int x, y;
            for (int e : arcs) {
                auto &a = S.arcs[e];
                if (c2[e] <= 0)
                    continue;
                CellInfo *other = nullptr;
                if (a.ni->driver.cell == cell) {
                    auto it = ctx->cells.find(a.sink);
                    if (it != ctx->cells.end())
                        other = it->second.get();
                } else
                    other = a.ni->driver.cell;
                if (other == nullptr || other == cell || other->bel == BelId() || !slice_xy(ctx, other->bel, x, y))
                    continue;
                sx += c2[e] * (x / 2);
                sy += c2[e] * y;
                sw += c2[e];
            }
            if (sw <= 0)
                continue;
            int tx = int(std::lround(sx / sw)), ty = int(std::lround(sy / sw));
            BelId old_bel = cell->bel;
            IdString bt = ctx->getBelType(old_bel);
            auto gt = grid.find(bt);
            if (gt == grid.end())
                continue;
            // the arcs whose weight a move of this cell (and of the cell it swaps with) can change
            double best_obj = objective(cur_lam, cur_soft);
            BelId best_bel;
            for (int ddx = -radius; ddx <= radius; ddx++)
                for (int ddy = -radius; ddy <= radius; ddy++) {
                    auto it = gt->second.find((int64_t(tx + ddx) << 20) | (ty + ddy));
                    if (it == gt->second.end())
                        continue;
                    for (BelId nb : it->second) {
                        if (nb == old_bel)
                            continue;
                        CellInfo *other = ctx->getBoundBelCell(nb);
                        if (other != nullptr && !movable(other))
                            continue;
                        int hp0 = cells_hpwl(ctx, cell, other);
                        ctx->unbindBel(old_bel);
                        if (other != nullptr)
                            ctx->unbindBel(nb);
                        ctx->bindBel(nb, cell, STRENGTH_WEAK);
                        if (other != nullptr)
                            ctx->bindBel(old_bel, other, STRENGTH_WEAK);
                        bool ok = ctx->isBelLocationValid(nb) && (other == nullptr || ctx->isBelLocationValid(old_bel));
                        double obj = 0;
                        if (ok) {
                            tried++;
                            std::vector<int> touched = arcs;
                            if (other != nullptr) {
                                auto oa = cell_arcs.find(other);
                                if (oa != cell_arcs.end())
                                    touched.insert(touched.end(), oa->second.begin(), oa->second.end());
                            }
                            std::vector<double> w2 = w;
                            double soft2 = cur_soft;
                            for (int e : touched) {
                                double nw = arc_weight(ctx, S.arcs[e]);
                                soft2 += c2[e] * (nw - w2[e]);
                                w2[e] = nw;
                            }
                            std::vector<int> cyc2 = cur_cyc;
                            double lr = 0, lo = 0;
                            for (int e : cyc2) {
                                lr += w2[e];
                                lo += S.arcs[e].o;
                            }
                            double lam2 =
                                    max_cycle_ratio(S.n, S.arcs, w2, d, cyc2, lo > 0 ? lr / lo - 1e-6 : 0);
                            int hp1 = cells_hpwl(ctx, cell, other);
                            obj = objective(lam2, soft2) + nu * (hp1 - hp0);
                            if (obj < best_obj - 1e-6) {
                                best_obj = obj;
                                best_bel = nb;
                            }
                        }
                        // undo
                        ctx->unbindBel(nb);
                        if (other != nullptr)
                            ctx->unbindBel(old_bel);
                        ctx->bindBel(old_bel, cell, STRENGTH_WEAK);
                        if (other != nullptr)
                            ctx->bindBel(nb, other, STRENGTH_WEAK);
                    }
                }
            if (best_bel != BelId()) {
                CellInfo *other = ctx->getBoundBelCell(best_bel);
                ctx->unbindBel(old_bel);
                if (other != nullptr)
                    ctx->unbindBel(best_bel);
                ctx->bindBel(best_bel, cell, STRENGTH_WEAK);
                if (other != nullptr)
                    ctx->bindBel(old_bel, other, STRENGTH_WEAK);
                std::vector<int> touched = arcs;
                if (other != nullptr) {
                    auto oa = cell_arcs.find(other);
                    if (oa != cell_arcs.end())
                        touched.insert(touched.end(), oa->second.begin(), oa->second.end());
                }
                for (int e : touched) {
                    double nw = arc_weight(ctx, S.arcs[e]);
                    cur_soft += c2[e] * (nw - w[e]);
                    w[e] = nw;
                }
                double lr = 0, lo = 0;
                for (int e : cur_cyc) {
                    lr += w[e];
                    lo += S.arcs[e].o;
                }
                cur_lam = max_cycle_ratio(S.n, S.arcs, w, d, cur_cyc, lo > 0 ? lr / lo - 1e-6 : 0);
                moves++;
            }
        }
        total_moves += moves;
        evaluate(ctx);
        log_info("async-refine: round %d: %d moves of %d tried, period %.0f -> %.0f ps\n", round + 1, moves, tried, lam0,
                 S.lam);
        if (moves == 0)
            break;
    }
    log_info("async-refine: done: %d moves, period %.0f -> %.0f ps\n", total_moves, lam_first, S.lam);
}

NEXTPNR_NAMESPACE_END
