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
 *  (default 0: off): every kernel connection into a unit with a matched delay gets k x the criticality of that delay's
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
    double scale = 0.15, data_k = 0;
    bool keep_sta = false;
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
    S.keep_sta = env_d("NEXTPNR_ASYNC_KEEP_STA", 0) != 0;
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
        } else if (fl[0] == "N" && fl.size() >= 3) {
            int id = atoi(fl[1].c_str());
            if (id < 0 || id >= S.n)
                log_error("async-timing: node id %d out of range\n", id);
            S.names[id].assign(fl.begin() + 2, fl.end());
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
    log_info("async-timing: template %s: P %.0f ps, %d nodes, %d arcs, %d mapped to (net, sink cell) connections; "
             "window %.2f P%s%s\n",
             f, S.P0, S.n, int(S.arcs.size()), S.mapped, S.scale, S.keep_sta ? ", analyser kept on unnamed nets" : "",
             S.data_k > 0 ? stringf(", data paths at %.2f x their line", S.data_k).c_str() : "");
    S.ok = !S.arcs.empty();
    return S.ok;
}

// the judge's delay from one of nextpnr's (a routed delay or predictDelay), at a band
double from_npnr(double d, double band)
{
    double fmin = 0.9203 * d - 247.6, smax = 0.9905 * d + 374.1;
    return std::max(30.0, fmin + band * (smax - fmin));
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
                       std::vector<int> &cyc)
{
    std::vector<int> pred;
    double lam = 0;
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
        if (last == -1)
            return lam;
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
    S.w.assign(m, 0);
    for (size_t e = 0; e < m; e++) {
        auto &a = S.arcs[e];
        double wire = a.wire0;
        if (a.ni != nullptr) {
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

bool async_timing_requested()
{
    const char *f = getenv("NEXTPNR_ASYNC_GRAPH");
    return f != nullptr && *f;
}

double async_wire_estimate(const Context *ctx, const NetInfo *ni, const PortRef &usr, double band)
{
    const CellInfo *dc = ni->driver.cell, *sc = usr.cell;
    if (dc == nullptr || sc == nullptr || dc->bel == BelId() || sc->bel == BelId())
        return -1;
    int x0, y0, x1, y1;
    if (slice_xy(ctx, dc->bel, x0, y0) && slice_xy(ctx, sc->bel, x1, y1)) {
        double dx = std::abs(x0 / 2 - x1 / 2), dy = std::abs(y0 - y1);
        double same = (x0 == x1 && y0 == y1) ? 1 : 0;
        double lf = std::log2(std::max<size_t>(1, ni->users.size()));
        double fmin = 204.7 + 93.2 * dx + 29.1 * dy - 14.8 * std::min(dy, 3.0) - 87.6 * std::min(dx, 2.0) -
                      54.8 * same + 48.7 * lf - 2.12 * dx * dy;
        double smax = 663.4 + 194.7 * dx + 60.8 * dy - 18.9 * std::min(dy, 3.0) - 184.6 * std::min(dx, 2.0) -
                      106.2 * same + 76.6 * lf - 4.37 * dx * dy;
        return std::max(60.0, fmin + band * (smax - fmin));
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
    return S.lam;
}

bool async_criticalities(Context *ctx, NetCriticalityMap *net_crit)
{
    if (!load(ctx))
        return false;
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
        for (size_t u : a.users) {
            if (c > nc.criticality.at(u)) {
                nc.criticality.at(u) = c;
                set++;
            }
        }
        if (S.data_k > 0 && c > 0) {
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
            for (size_t i = 0; i < ni->users.size(); i++) {
                const CellInfo *sc = ni->users.at(i).cell;
                if (sc == nullptr)
                    continue;
                const std::string &cn = sc->name.str(ctx);
                if (cn.compare(0, 14, "bridge_i.udut.") != 0 || cn.find(".chain.g[") != std::string::npos)
                    continue;
                auto it = unit_crit.find(cn.substr(0, cn.find('.', 14)));
                if (it == unit_crit.end())
                    continue;
                float c = float(S.data_k) * it->second;
                if (c > nc.criticality.at(i)) {
                    nc.criticality.at(i) = c;
                    dset++;
                }
            }
        }
    }
    if (S.calls <= 3 || (S.calls % 10) == 0) {
        int ncrit = 0;
        for (double c : S.crit)
            ncrit += c > 0.5;
        log_info("async-timing: call %d: period %.0f ps, %d of %d arcs above criticality 0.5, %d connections set%s\n",
                 S.calls, S.lam, ncrit, int(S.arcs.size()), set,
                 S.data_k > 0 ? stringf(", %d data connections", dset).c_str() : "");
    }
    return true;
}

NEXTPNR_NAMESPACE_END
