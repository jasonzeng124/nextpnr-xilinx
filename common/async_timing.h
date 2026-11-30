/*
 *  asyncfpga3 npnr: cycle-time timing for bundled-data asynchronous circuits.
 *
 *  Our circuits are rings of handshakes with no clock; nextpnr runs with --ignore-loops, which cuts every ring, so its
 *  timing analysis (and every criticality the placers and the router read) says nothing about the cycle that sets
 *  the period.  NEXTPNR_ASYNC_GRAPH=FILE gives nextpnr the circuit's timed event graph (npnr/tools/mk_template.py,
 *  from research/tools/eventgraph/eventgraph.py on a route of the same netlist): which net's event enables which,
 *  through which cell, with how many tokens.  Every call to get_criticalities() then puts the current placement's (or
 *  route's) wire delay on each arc, computes the period -- the graph's maximum cycle ratio -- and gives each
 *  connection the criticality of the worst cycle through it.  Unset: nothing here runs.
 */

#ifndef ASYNC_TIMING_H
#define ASYNC_TIMING_H

#include "nextpnr.h"
#include "timing.h"

NEXTPNR_NAMESPACE_BEGIN

// True when NEXTPNR_ASYNC_GRAPH names a template (it is loaded on first use).
bool async_timing_requested();

// Replace the criticality of every kernel connection with the cycle-time criticality (see above).  Returns false when
// no template is set.
bool async_criticalities(Context *ctx, NetCriticalityMap *net_crit);

// The period (ps, in the judge's units) at the current placement / route; -1 when no template is set.
double async_period(Context *ctx, const char *stage);

// NEXTPNR_ASYNC_REFINE=R (default 0: off): after the placer, R rounds of a cycle-time detailed placement -- every
// movable cell on a critical arc tries the bels around its critical neighbours and keeps the move only if the period
// (exact, from the graph) improves, a criticality-weighted delay sum breaking ties, wirelength guarding the rest.
void async_refine(Context *ctx);

// A placement-time estimate of a connection's wire delay in the judge's units (prjxray Elmore at the flow column's
// band 0.288), fitted on a routed v14 kernel (npnr/tools/fit_wire.py); -1 when either end is unplaced.
double async_wire_estimate(const Context *ctx, const NetInfo *net, const PortRef &sink, double band = 0.288,
                           bool allow_direct = true);

// NEXTPNR_DIRECT=1 (default off): the CLB's direct LOGIC_OUTS -> IMUX pips priced in the estimate above, and in the A6
// pass.  direct_on(): the knob; direct_delay_to(): the judge's delay (ps, flow column) of a direct pip from the net's
// driver into logical pin `as` of the LUT at sink_bel, -1 if there is none.
bool direct_on();
bool est2_on();
double direct_delay_to(const Context *ctx, const NetInfo *net, BelId sink_bel, IdString as);
// the (sink LUT bel, logical pin, physical pin 0..5 = A1..A6) a cell output (bel, bel pin) reaches through one direct
// pip (cached)
struct DirectHop
{
    BelId bel;
    IdString pin;
    int phys;
};
const std::vector<DirectHop> &direct_hops(const Context *ctx, BelId src, IdString src_pin);
// after routing: how many connections that can take a direct pip do (log)
void direct_report(Context *ctx);

NEXTPNR_NAMESPACE_END

#endif
