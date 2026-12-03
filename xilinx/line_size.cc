/*
 *  asyncfpga3 npnr: delay-line sizing in place, after routing.
 *
 *  A bundled-data delay line is a chain of LUT elements <base>.chain.g[0..n-1].u (asyncfpga3 cells/rtl/bd_latch.v:
 *  bd_delay, bd_delay_gated): g[0] is a LUT1 on the line's input; g[k>=1] is a LUT1 (a symmetric line) or a LUT2 whose
 *  I1 is the side input (the line's input, or the gate).  The flow sizes its lines outside nextpnr: route, time with
 *  the sizing rule, re-size, rebuild (research/tools/auto/auto_size.sh: a median 11 routes per kernel and seed on flow
 *  v16, every rebuild re-drawing every margin).  Here a line changes length in place on the routed design:
 *   - shorter: its last elements are deleted, and the new last element drives the line's output net;
 *   - longer: copies of the line's own element are chained at its tail, on the nearest free LUT sites;
 *  and router2 routes only what an edit touched (it keeps every valid existing route), so every other net, and every
 *  margin the rule measured on it, stays as it was.
 *
 *  Kernel lines only (bridge_i.udut.*).  A line found with one element has no element g[k>=1] to copy (its kind and
 *  side input are not visible), so it is never lengthened: the flow starts every sized line at >= 2.
 *
 *  NEXTPNR_SIZE_SET=<file>: one pass of edits, lines "<chain base> <elements>" (a test of the edits).
 *  NEXTPNR_SIZER=<cmd>: rounds; each writes the routed design as it will be written (the LUT pin permutation applied
 *  to the cell state, then undone) to <dir>/r<round>/{routed.json,nextpnr.sdf}, runs "<cmd> <dir>/r<round> <round>",
 *  which runs the flow's sizing rule unchanged and writes <dir>/r<round>/chains.tsv ("<chain base> <elements>") and
 *  status.txt ("clean 0" or "short <rows>"), and applies the proposal.  Rounds 1-2 follow it; later rounds only
 *  lengthen.  NEXTPNR_SIZER_ROUNDS (default 6) edit rounds, then one last evaluation; NEXTPNR_SIZER_DIR (default
 *  ./sizer).
 */

#include <algorithm>
#include <array>
#include <set>
#include <unordered_set>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <map>
#include <regex>
#include <sstream>
#include "design_utils.h"
#include "jsonwrite.h"
#include "log.h"
#include "nextpnr.h"
#include "router2.h"
#include "timing.h"
#include "util.h"

NEXTPNR_NAMESPACE_BEGIN

namespace {

struct ElemTemplate
{
    bool valid = false;
    IdString type;
    std::unordered_map<IdString, Property> params, attrs;
    std::vector<std::pair<IdString, PortType>> ports;
    std::unordered_map<IdString, IdString> pins;
    IdString port_i0, port_i1; // the packed ports of logical I0 / I1
};

struct LineState
{
    ElemTemplate tmpl;     // what an added element is a copy of (an element g[k>=1] as found)
    bool has_side = false; // LUT2 elements with a side input
    IdString side;         // the side input's net
};

struct Chain
{
    std::string base;
    std::vector<CellInfo *> el; // g[0..n-1]
};

// the port of a packed LUT (before fixupRouting) that carries logical input `l` ("I0", "I1")
IdString logical_port(Context *ctx, const CellInfo *c, const std::string &l)
{
    std::vector<IdString> ports;
    for (auto &p : c->ports)
        ports.push_back(p.first);
    std::sort(ports.begin(), ports.end(), [&](IdString a, IdString b) { return a.str(ctx) < b.str(ctx); });
    for (auto p : ports) {
        auto it = c->attrs.find(ctx->id("X_ORIG_PORT_" + p.str(ctx)));
        if (it != c->attrs.end() && it->second.as_string() == l)
            return p;
    }
    return IdString();
}

std::map<std::string, Chain> find_chains(Context *ctx)
{
    static const std::regex re("^(bridge_i\\.udut\\..*)\\.chain\\.g\\[([0-9]+)\\]\\.u$");
    std::map<std::string, std::map<int, CellInfo *>> m;
    for (auto &cp : ctx->cells) {
        CellInfo *c = cp.second.get();
        if (c->type != id_SLICE_LUTX)
            continue;
        const std::string &n = c->name.str(ctx);
        if (n.compare(0, 14, "bridge_i.udut.") != 0 || n.find(".chain.g[") == std::string::npos)
            continue;
        std::smatch mm;
        if (!std::regex_match(n, mm, re))
            continue;
        m[mm[1].str()][std::stoi(mm[2].str())] = c;
    }
    std::map<std::string, Chain> out;
    for (auto &b : m) {
        Chain ch;
        ch.base = b.first;
        int i = 0;
        bool ok = true;
        for (auto &e : b.second) {
            if (e.first != i++) {
                ok = false;
                break;
            }
            ch.el.push_back(e.second);
        }
        if (!ok) {
            log_warning("sizer: line %s is not g[0..n-1]; left alone\n", b.first.c_str());
            continue;
        }
        out[b.first] = ch;
    }
    return out;
}

ElemTemplate capture(Context *ctx, const CellInfo *c)
{
    ElemTemplate t;
    t.valid = true;
    t.type = c->type;
    t.params = c->params;
    t.attrs = c->attrs;
    for (auto a : {"NEXTPNR_BEL", "BEL_STRENGTH", "hdlname", "src"})
        t.attrs.erase(ctx->id(a));
    for (auto &p : c->ports)
        t.ports.emplace_back(p.first, p.second.type);
    std::sort(t.ports.begin(), t.ports.end(),
              [&](const std::pair<IdString, PortType> &a, const std::pair<IdString, PortType> &b) {
                  return a.first.str(ctx) < b.first.str(ctx);
              });
    t.pins = c->pins;
    t.port_i0 = logical_port(ctx, c, "I0");
    t.port_i1 = logical_port(ctx, c, "I1");
    return t;
}

void delete_net(Context *ctx, NetInfo *ni)
{
    NPNR_ASSERT(ni->driver.cell == nullptr && ni->users.empty());
    IdString name = ni->name;
    std::vector<IdString> al = ni->aliases;
    ctx->ripupNet(name);
    for (auto a : al)
        ctx->net_aliases.erase(a);
    ctx->net_aliases.erase(name);
    ctx->nets.erase(name);
}

IdString fresh_net(Context *ctx, const std::string &want)
{
    std::string n = want;
    int k = 0;
    while (ctx->nets.count(ctx->id(n)) || ctx->net_aliases.count(ctx->id(n)))
        n = want + "$sz" + std::to_string(++k);
    return ctx->id(n);
}

// unbind every wire of the net that no remaining sink's route passes through
void prune_net(Context *ctx, NetInfo *ni)
{
    std::unordered_set<WireId> keep;
    for (auto &u : ni->users) {
        WireId w = ctx->getNetinfoSinkWire(ni, u);
        while (w != WireId() && ni->wires.count(w) && keep.insert(w).second) {
            PipId p = ni->wires.at(w).pip;
            if (p == PipId())
                break;
            w = ctx->getPipSrcWire(p);
        }
    }
    std::vector<WireId> drop;
    for (auto &w : ni->wires)
        if (!keep.count(w.first))
            drop.push_back(w.first);
    for (auto w : drop)
        ctx->unbindWire(w);
}

bool pins_free(Context *ctx, BelId bel)
{
    for (IdString p : ctx->getBelPins(bel)) {
        WireId w = ctx->getBelPinWire(bel, p);
        if (w != WireId() && !ctx->checkWireAvail(w))
            return false;
    }
    return true;
}

// the nearest LUT site (6LUT, its 5LUT free too, no route on their pins) to `at` that is legal for c; binds c there
bool place_near(Context *ctx, CellInfo *c, Loc at, int maxr = 40)
{
    for (int r = 0; r <= maxr; r++) {
        std::vector<std::pair<std::array<int, 3>, BelId>> cand;
        for (int x = at.x - r; x <= at.x + r; x++)
            for (int y = at.y - r; y <= at.y + r; y++) {
                if (std::max(std::abs(x - at.x), std::abs(y - at.y)) != r)
                    continue;
                if (x < 0 || y < 0 || x >= ctx->getGridDimX() || y >= ctx->getGridDimY())
                    continue;
                for (BelId b : ctx->getBelsByTile(x, y)) {
                    if (ctx->getBelType(b) != id_SLICE_LUTX)
                        continue;
                    Loc l = ctx->getBelLocation(b);
                    if ((l.z & 0xF) != BEL_6LUT)
                        continue;
                    BelId b5 = ctx->getBelByLocation(Loc(l.x, l.y, (l.z & ~0xF) | BEL_5LUT));
                    if (!ctx->checkBelAvail(b) || (b5 != BelId() && !ctx->checkBelAvail(b5)))
                        continue;
                    // a free slot may still carry a route: a LUT route-through or a ground driver uses its pin wires,
                    // and binding a cell there makes that pip unavailable (router2 then fails to bind the arc)
                    if (!pins_free(ctx, b) || (b5 != BelId() && !pins_free(ctx, b5)))
                        continue;
                    cand.push_back({{std::abs(x - at.x) + std::abs(y - at.y), x * 4096 + y, l.z}, b});
                }
            }
        std::sort(cand.begin(), cand.end(),
                  [](const std::pair<std::array<int, 3>, BelId> &a, const std::pair<std::array<int, 3>, BelId> &b) {
                      return a.first < b.first;
                  });
        for (auto &cd : cand) {
            ctx->bindBel(cd.second, c, STRENGTH_WEAK);
            if (ctx->isBelLocationValid(cd.second))
                return true;
            ctx->unbindBel(cd.second);
        }
    }
    return false;
}

struct EditCount
{
    int grown = 0, cut = 0, added = 0, removed = 0, refused = 0;
};

} // namespace

// set chain `ch` to m elements in place; the nets an edit touched go to `rip` (route anew) or `prune` (lost sinks)
static bool resize_line(Arch *arch, Chain &ch, LineState &ls, int m, std::set<IdString> &rip, std::set<IdString> &prune,
                        EditCount &ec)
{
    Context *ctx = arch->getCtx();
    int n = int(ch.el.size());
    if (m == n)
        return true;
    if (m < 1) {
        ec.refused++;
        return false;
    }
    CellInfo *tail = ch.el.back();
    NetInfo *z = get_net_or_empty(tail, id_O6);
    if (z == nullptr) {
        log_warning("sizer: line %s has no output net; left alone\n", ch.base.c_str());
        ec.refused++;
        return false;
    }
    if (m < n) {
        disconnect_port(ctx, tail, id_O6);
        for (int k = n - 1; k >= m; k--) {
            CellInfo *c = ch.el[k];
            std::vector<std::pair<IdString, NetInfo *>> conn;
            for (auto &p : c->ports)
                if (p.second.net != nullptr)
                    conn.emplace_back(p.first, p.second.net);
            for (auto &pn : conn)
                disconnect_port(ctx, c, pn.first);
            if (c->bel != BelId())
                ctx->unbindBel(c->bel);
            // a cluster the element heads (the packer pairs a LUT with the flip-flop it drives) or belongs to: after
            // routing the placement stays, so the links just go
            for (CellInfo *chld : c->constr_children) {
                chld->constr_parent = nullptr;
                chld->constr_x = chld->UNCONSTR;
                chld->constr_y = chld->UNCONSTR;
                chld->constr_z = chld->UNCONSTR;
                chld->constr_abs_z = false;
            }
            c->constr_children.clear();
            if (c->constr_parent != nullptr) {
                auto &v = c->constr_parent->constr_children;
                v.erase(std::remove(v.begin(), v.end(), c), v.end());
                c->constr_parent = nullptr;
            }
            IdString cname = c->name;
            ctx->cells.erase(cname);
            for (auto &pn : conn) {
                NetInfo *ni = pn.second;
                if (ni->driver.cell == nullptr && ni->users.empty())
                    delete_net(ctx, ni);
                else
                    prune.insert(ni->name);
            }
        }
        CellInfo *nt = ch.el[m - 1];
        NetInfo *s = get_net_or_empty(nt, id_O6);
        if (s != nullptr) {
            if (!s->users.empty())
                log_error("sizer: %s drives more than the next element of its line\n", nt->name.c_str(ctx));
            disconnect_port(ctx, nt, id_O6);
            delete_net(ctx, s);
        }
        connect_port(ctx, z, nt, id_O6);
        ch.el.resize(m);
        ctx->assignCellInfo(nt);
        rip.insert(z->name);
        ec.cut++;
        ec.removed += n - m;
        return true;
    }
    // longer
    if (!ls.tmpl.valid || ls.tmpl.port_i0 == IdString() || (ls.has_side && ls.tmpl.port_i1 == IdString())) {
        log_warning("sizer: line %s: no element to copy (found with one element); not lengthened\n", ch.base.c_str());
        ec.refused++;
        return false;
    }
    NetInfo *side = nullptr;
    if (ls.has_side) {
        if (!ctx->nets.count(ls.side)) {
            log_warning("sizer: line %s: side input net gone; not lengthened\n", ch.base.c_str());
            ec.refused++;
            return false;
        }
        side = ctx->nets.at(ls.side).get();
    }
    const ElemTemplate &t = ls.tmpl;
    disconnect_port(ctx, tail, id_O6);
    CellInfo *prev = tail;
    for (int k = n; k < m; k++) {
        IdString cn = ctx->id(ch.base + ".chain.g[" + std::to_string(k) + "].u");
        if (ctx->cells.count(cn))
            log_error("sizer: cell %s exists\n", cn.c_str(ctx));
        std::unique_ptr<CellInfo> nc{new CellInfo};
        nc->name = cn;
        nc->type = t.type;
        nc->params = t.params;
        nc->attrs = t.attrs;
        nc->pins = t.pins;
        for (auto &p : t.ports) {
            nc->ports[p.first].name = p.first;
            nc->ports[p.first].type = p.second;
            nc->ports[p.first].net = nullptr;
        }
        CellInfo *c = nc.get();
        ctx->cells[cn] = std::move(nc);
        NetInfo *s = ctx->createNet(fresh_net(ctx, ch.base + ".chain.s[" + std::to_string(k) + "]"));
        connect_port(ctx, s, prev, id_O6);
        connect_port(ctx, s, c, t.port_i0);
        if (side != nullptr)
            connect_port(ctx, side, c, t.port_i1);
        ctx->assignCellInfo(prev);
        ctx->assignCellInfo(c);
        if (!place_near(ctx, c, ctx->getBelLocation(prev->bel)))
            log_error("sizer: no free LUT site near %s for %s\n", prev->name.c_str(ctx), cn.c_str(ctx));
        rip.insert(s->name);
        ch.el.push_back(c);
        prev = c;
    }
    connect_port(ctx, z, prev, id_O6);
    ctx->assignCellInfo(prev);
    rip.insert(z->name);
    ec.grown++;
    ec.added += m - n;
    return true;
}

void Arch::sizeLines()
{
    Context *ctx = getCtx();
    auto t0 = std::chrono::steady_clock::now();
    std::map<std::string, Chain> chains = find_chains(ctx);
    std::map<std::string, LineState> state;
    for (auto &cp : chains) {
        Chain &ch = cp.second;
        LineState &ls = state[cp.first];
        if (ch.el.size() >= 2) {
            CellInfo *e = ch.el[1];
            ls.tmpl = capture(ctx, e);
            ls.has_side = str_or_default(e->attrs, id("X_ORIG_TYPE")) == "LUT2" && ls.tmpl.port_i1 != IdString();
            if (ls.has_side) {
                NetInfo *sn = get_net_or_empty(e, ls.tmpl.port_i1);
                if (sn == nullptr)
                    ls.has_side = false, ls.tmpl.valid = false;
                else
                    ls.side = sn->name;
            }
        }
    }
    int elems = 0;
    for (auto &cp : chains)
        elems += int(cp.second.el.size());
    log_info("sizer: %d kernel delay lines, %d elements\n", int(chains.size()), elems);

    auto reroute = [&](std::set<IdString> &rip, std::set<IdString> &prune) {
        for (auto n : prune)
            if (nets.count(n) && !rip.count(n))
                prune_net(ctx, nets.at(n).get());
        for (auto n : rip)
            if (nets.count(n))
                ctx->ripupNet(n);
        // the constant nets are laid after the signal nets (route()'s fill pass, routeVcc), and router2 never moves
        // one: a re-routed signal net that needs a wire GND holds cannot converge (memsum s1: INT_L_X14Y52/BYP_ALT4,
        // core_o_req against $PACKER_GND_NET, 1 overused wire for 50 iterations).  Rip them and lay them again after.
        for (auto cn : {id("$PACKER_GND_NET"), id("$PACKER_VCC_NET")})
            if (nets.count(cn))
                ctx->ripupNet(cn);
        auto cfg = Router2Cfg(ctx);
        cfg.bb_margin_x = 4;
        cfg.bb_margin_y = 4;
        cfg.backwards_max_iter = 200;
        cfg.perf_profile = true;
        cfg.keep_routed = true;
        lut_pin_routing = !lut_pin_wire.empty();
        router2(ctx, cfg);
        lut_pin_routing = false;
        routeVcc();
        repairConstSinks();
    };
    auto apply = [&](const std::map<std::string, int> &tgt, bool raise_only, EditCount &ec) {
        std::set<IdString> rip, prune;
        for (auto &t : tgt) {
            auto it = chains.find(t.first);
            if (it == chains.end())
                continue;
            int n = int(it->second.el.size()), m = t.second;
            if (raise_only)
                m = std::max(m, n);
            if (m != n)
                resize_line(this, it->second, state[t.first], m, rip, prune, ec);
        }
        if (!rip.empty() || !prune.empty())
            reroute(rip, prune);
    };
    auto read_targets = [&](const std::string &fn) {
        std::map<std::string, int> tgt;
        std::ifstream f(fn);
        std::string base;
        int m;
        while (f >> base >> m)
            tgt[base] = m;
        return tgt;
    };

    if (const char *set = getenv("NEXTPNR_SIZE_SET")) {
        EditCount ec;
        double f0 = sizerWrite("");
        apply(read_targets(set), false, ec);
        double f1 = sizerWrite("");
        int after = 0;
        for (auto &cp : chains)
            after += int(cp.second.el.size());
        log_info("sizer: NEXTPNR_SIZE_SET %s: %d line(s) lengthened (+%d), %d shortened (-%d), %d refused; %d -> %d "
                 "elements; bench clock %.2f -> %.2f MHz (%.1fs)\n",
                 set, ec.grown, ec.added, ec.cut, ec.removed, ec.refused, elems, after, f0, f1,
                 std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
        return;
    }
    const char *sizer = getenv("NEXTPNR_SIZER");
    if (sizer == nullptr)
        return;
    std::string dir = getenv("NEXTPNR_SIZER_DIR") ? getenv("NEXTPNR_SIZER_DIR") : "sizer";
    int rounds = getenv("NEXTPNR_SIZER_ROUNDS") ? atoi(getenv("NEXTPNR_SIZER_ROUNDS")) : 6;
    // NEXTPNR_SIZER_FMIN=<MHz>: a first route whose bench clock is below it fails here, before any rule evaluation, so
    // the flow re-places at once instead of after the rounds (a route the rounds cannot speed up)
    double fmin = getenv("NEXTPNR_SIZER_FMIN") ? atof(getenv("NEXTPNR_SIZER_FMIN")) : 0.0;
    std::ofstream summary;
    // NEXTPNR_SIZER_REPLACE: before the run starts again, this attempt's round dirs and race_lines.txt (which the rounds
    // read) move to DIR/attemptK, so the next attempt starts from a dir like a fresh run's (summary.txt is appended to)
    auto set_aside = [&]() {
        std::string a = "attempt" + std::to_string(getCtx()->replace_attempt + 1);
        std::string cmd = "cd '" + dir + "' && mkdir -p " + a + " && for f in r[0-9]* race_lines.txt; do if [ -e \"$f\" ]; " +
                          "then mv \"$f\" " + a + "/ || exit 1; fi; done";
        if (system(cmd.c_str()) != 0)
            log_error("sizer: cannot set %s/%s aside\n", dir.c_str(), a.c_str());
    };
    if (system(("mkdir -p '" + dir + "'").c_str()) == 0)
        summary.open(dir + "/summary.txt", getCtx()->replace_attempt > 0 ? std::ios::app : std::ios::trunc);
    for (int r = 1; r <= rounds + 1; r++) {
        auto tr = std::chrono::steady_clock::now();
        std::string rd = dir + "/r" + std::to_string(r);
        if (system(("mkdir -p '" + rd + "'").c_str()) != 0)
            log_error("sizer: cannot make %s\n", rd.c_str());
        double fm = sizerWrite(rd);
        if (r == 1 && fmin > 0 && fm < fmin) {
            if (summary)
                summary << "round 1 bench_clock " << fm << " below fmin " << fmin << "\n" << std::flush;
            // NEXTPNR_SIZER_REPLACE=N: while tries are left, the run starts again in this process on the next seed
            // (common/command.cc's exec()); the flow sees only the route that made it, or the last attempt's refusal
            if (getCtx()->replace_left > 0) {
                log_info("sizer: bench clock %.2f MHz < %.2f MHz after the first route (NEXTPNR_SIZER_FMIN): re-place "
                         "in this process, %d attempt(s) left (NEXTPNR_SIZER_REPLACE)\n",
                         fm, fmin, getCtx()->replace_left);
                if (summary)
                    summary << "re-place: attempt " << getCtx()->replace_attempt + 1 << " missed; next seed\n"
                            << std::flush;
                set_aside();
                throw replace_request_exception();
            }
            // worded as build_bench.sh's refusal ("TIMING FAILED: X MHz < Y MHz target"), which it copies from this
            // ERROR line into build.log, so auto_size.sh's bench-clock retry (seed S+100, S+200) catches it unchanged
            log_error("sizer: TIMING FAILED: %.2f MHz < %.2f MHz target (bench clock after the first route, "
                      "NEXTPNR_SIZER_FMIN): re-place before any rule evaluation\n",
                      fm, fmin);
        }
        std::string cmd = std::string(sizer) + " '" + rd + "' " + std::to_string(r) + " > '" + rd + "/sizer.log' 2>&1";
        int rc = system(cmd.c_str());
        std::string status = "none";
        {
            std::ifstream f(rd + "/status.txt");
            std::getline(f, status);
        }
        if (rc != 0 || status.empty() || status == "none") {
            log_warning("sizer: round %d: %s failed (rc %d); the route stays as it is\n", r, sizer, rc);
            if (summary)
                summary << "round " << r << " sizer failed rc " << rc << "\n";
            break;
        }
        std::map<std::string, int> tgt = read_targets(rd + "/chains.tsv");
        bool raise_only = r > 2;
        int up = 0, down = 0;
        for (auto &t : tgt) {
            auto it = chains.find(t.first);
            if (it == chains.end())
                continue;
            int n = int(it->second.el.size());
            if (t.second > n)
                up++;
            else if (t.second < n && !raise_only)
                down++;
        }
        double ts = std::chrono::duration<double>(std::chrono::steady_clock::now() - tr).count();
        bool clean = status.compare(0, 5, "clean") == 0;
        bool last = r == rounds + 1 || (up == 0 && down == 0);
        EditCount ec;
        if (!last)
            apply(tgt, raise_only, ec);
        int now = 0;
        for (auto &cp : chains)
            now += int(cp.second.el.size());
        log_info("sizer: round %d: rule %s; proposal lengthens %d, shortens %d%s; applied +%d / -%d elements, %d "
                 "refused; %d elements; bench clock %.2f MHz before the edits; %.1fs\n",
                 r, status.c_str(), up, down, raise_only ? " (raise only)" : "", ec.added, ec.removed, ec.refused,
                 now, fm, ts);
        if (summary)
            summary << "round " << r << " " << status << " up " << up << " down " << down << " added " << ec.added
                    << " removed " << ec.removed << " refused " << ec.refused << " elements " << now << " seconds "
                    << ts << " bench_clock " << fm << (last ? " final" : "") << "\n"
                    << std::flush;
        if (last) {
            log_info("sizer: %s after %d evaluation(s): %d -> %d elements (%.1fs)\n", clean ? "CLEAN" : "NOT CLEAN", r,
                     elems, now, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
            // the last round made no edit, so fm is the shipped route's bench clock: below NEXTPNR_SIZER_FMIN,
            // build_bench.sh would refuse it and the flow retry on the next seed; with tries left, do that here
            if (fmin > 0 && fm < fmin && getCtx()->replace_left > 0) {
                log_info("sizer: bench clock %.2f MHz < %.2f MHz after the rounds (NEXTPNR_SIZER_FMIN): re-place in "
                         "this process, %d attempt(s) left (NEXTPNR_SIZER_REPLACE)\n",
                         fm, fmin, getCtx()->replace_left);
                if (summary)
                    summary << "re-place: attempt " << getCtx()->replace_attempt + 1
                            << " missed after the rounds; next seed\n"
                            << std::flush;
                set_aside();
                throw replace_request_exception();
            }
            break;
        }
    }
    std::ofstream fin(dir + "/chains_final.tsv");
    for (auto &cp : chains)
        fin << cp.first << "\t" << cp.second.el.size() << "\n";
}

// write the routed design as nextpnr will write it (fixupRouting's LUT pin permutation applied), then undo the
// permutation, so the rounds can edit and route on.  Returns the slowest clock's fmax (MHz) on that state, timed as
// the final report times it (LUT input pin delays charged unless NEXTPNR_LUT_PIN_STA=0).  dir "": time only.
double Arch::sizerWrite(const std::string &dir)
{
    Context *ctx = getCtx();
    struct Snap
    {
        CellInfo *c;
        std::vector<std::pair<IdString, PortType>> ports;
        std::vector<NetInfo *> nets;
        std::unordered_map<IdString, IdString> pins;
        std::unordered_map<IdString, Property> attrs;
    };
    std::vector<Snap> snaps;
    for (auto &cp : cells) {
        CellInfo *c = cp.second.get();
        if (c->type != id_SLICE_LUTX)
            continue;
        Snap s;
        s.c = c;
        for (auto &p : c->ports) {
            s.ports.emplace_back(p.first, p.second.type);
            s.nets.push_back(p.second.net);
        }
        s.pins = c->pins;
        s.attrs = c->attrs;
        snaps.push_back(std::move(s));
    }
    fixupRouting(true);
    if (!dir.empty()) {
        archInfoToAttributes();
        {
            std::string fn = dir + "/routed.json";
            std::ofstream f(fn);
            if (!write_json_file(f, fn, ctx))
                log_error("sizer: writing %s failed\n", fn.c_str());
        }
        {
            std::ofstream f(dir + "/nextpnr.sdf");
            ctx->writeSDF(f, false);
        }
    }
    double fmax = 0;
    {
        const char *e = getenv("NEXTPNR_LUT_PIN_STA");
        bool old = lut_pin_routing;
        if (e == nullptr || atoi(e) != 0) {
            if (lut_pin_wire.empty())
                setupLutPinWires();
            lut_pin_routing = true;
        }
        std::map<IdString, double> fm;
        timing_analysis(ctx, false /* slack_histogram */, true /* print_fmax */, false /* print_path */,
                        false /* warn_on_failure */, &fm);
        lut_pin_routing = old;
        for (auto &c : fm)
            if (fmax == 0 || c.second < fmax)
                fmax = c.second;
    }
    int restored = 0;
    for (auto &s : snaps) {
        CellInfo *c = s.c;
        bool same = c->ports.size() == s.ports.size() && c->pins == s.pins;
        for (size_t i = 0; same && i < s.ports.size(); i++) {
            auto it = c->ports.find(s.ports[i].first);
            same = it != c->ports.end() && it->second.net == s.nets[i];
        }
        c->attrs = s.attrs;
        if (same)
            continue;
        restored++;
        std::vector<IdString> cur;
        for (auto &p : c->ports)
            if (p.second.net != nullptr)
                cur.push_back(p.first);
        for (auto p : cur)
            disconnect_port(ctx, c, p);
        c->ports.clear();
        for (auto &p : s.ports) {
            c->ports[p.first].name = p.first;
            c->ports[p.first].type = p.second;
            c->ports[p.first].net = nullptr;
        }
        for (size_t i = 0; i < s.ports.size(); i++)
            if (s.nets[i] != nullptr)
                connect_port(ctx, s.nets[i], c, s.ports[i].first);
        c->pins = s.pins;
        assignCellInfo(c);
    }
    log_info("sizer: wrote %s (%d LUT cells' pin permutation undone); bench clock %.2f MHz\n",
             dir.empty() ? "nothing" : dir.c_str(), restored, fmax);
    return fmax;
}

NEXTPNR_NAMESPACE_END
