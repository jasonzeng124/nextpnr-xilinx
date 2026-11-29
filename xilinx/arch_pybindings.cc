/*
 *  nextpnr -- Next Generation Place and Route
 *
 *  Copyright (C) 2020  David Shah <dave@ds0.me>
 *
 *  Permission to use, copy, modify, and/or distribute this software for any
 *  purpose with or without fee is hereby granted, provided that the above
 *  copyright notice and this permission notice appear in all copies.
 *
 *  THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 *  WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 *  MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 *  ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 *  WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 *  ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 *  OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 *
 */

#ifndef NO_PYTHON

#include "arch_pybindings.h"
#include "nextpnr.h"
#include "pybindings.h"

NEXTPNR_NAMESPACE_BEGIN

// Exposes Arch::getCellDelay to Python for real per-cell-arc routed-timing
// extraction (async-hls's postroute_audit.py needs this for XC7, mirroring
// the ice40 getCellDelay binding). Not in arch_pybindings_shared.h since
// DelayInfo's shape (a plain {delay} here) is xilinx-specific; keeping it
// out of the shared header avoids touching the other (already-validated)
// arches at all.
static boost::python::tuple xilinx_get_cell_delay_wrapper(Context &ctx, PythonConversion::ContextualWrapper<CellInfo &> cell,
                                                            std::string fromPort, std::string toPort)
{
    DelayInfo dq;
    bool found = ctx.getCellDelay(&(cell.base), ctx.id(fromPort), ctx.id(toPort), dq);
    return boost::python::make_tuple(found, dq.delay);
}

// Routed net-arc delay (net name, sink cell name, sink port name) -> ps,
// or -1 if not found. Looked up by string name (not by passing NetInfo/
// PortRef Python objects across the boundary) since neither is registered
// with boost::python here in a way that round-trips cleanly -- string
// lookup sidesteps that entirely and is simple enough for an audit script.
static float xilinx_get_route_delay_ps_wrapper(Context &ctx, std::string netName, std::string cellName,
                                                std::string portName)
{
    auto it = ctx.nets.find(ctx.id(netName));
    if (it == ctx.nets.end())
        return -1.0f;
    NetInfo *net = it->second.get();
    IdString target_cell = ctx.id(cellName);
    IdString target_port = ctx.id(portName);
    for (auto &usr : net->users) {
        if (usr.cell != nullptr && usr.cell->name == target_cell && usr.port == target_port) {
            return (float)ctx.getNetinfoRouteDelay(net, usr);
        }
    }
    return -1.0f;
}

void arch_wrap_python()
{
    using namespace PythonConversion;
    class_<ArchArgs>("ArchArgs");

    class_<BelId>("BelId").def_readwrite("index", &BelId::index);

    class_<WireId>("WireId").def_readwrite("index", &WireId::index);

    class_<PipId>("PipId").def_readwrite("index", &PipId::index);

    class_<BelPin>("BelPin").def_readwrite("bel", &BelPin::bel).def_readwrite("pin", &BelPin::pin);

    auto arch_cls = class_<Arch, Arch *, bases<BaseCtx>, boost::noncopyable>("Arch", init<ArchArgs>());
    auto ctx_cls = class_<Context, Context *, bases<Arch>, boost::noncopyable>("Context", no_init)
                           .def("checksum", &Context::checksum)
                           .def("pack", &Context::pack)
                           .def("place", &Context::place)
                           .def("route", &Context::route)
                           .def("reportClockFmaxJson", &Context::reportClockFmaxJson);

    fn_wrapper_2a<Context, decltype(&Context::isValidBelForCell), &Context::isValidBelForCell, pass_through<bool>,
                  addr_and_unwrap<CellInfo>, conv_from_str<BelId>>::def_wrap(ctx_cls, "isValidBelForCell");

    ctx_cls.def("getCellDelay", &xilinx_get_cell_delay_wrapper);
    ctx_cls.def("getRouteDelayPs", &xilinx_get_route_delay_ps_wrapper);

    typedef std::unordered_map<IdString, std::unique_ptr<CellInfo>> CellMap;
    typedef std::unordered_map<IdString, std::unique_ptr<NetInfo>> NetMap;
    typedef std::unordered_map<IdString, IdString> AliasMap;
    typedef std::unordered_map<IdString, HierarchicalCell> HierarchyMap;

    auto belpin_cls = class_<ContextualWrapper<BelPin>>("BelPin", no_init);
    readonly_wrapper<BelPin, decltype(&BelPin::bel), &BelPin::bel, conv_to_str<BelId>>::def_wrap(belpin_cls, "bel");
    readonly_wrapper<BelPin, decltype(&BelPin::pin), &BelPin::pin, conv_to_str<IdString>>::def_wrap(belpin_cls, "pin");

    typedef UphillPipRange AliasPipRange;

#include "arch_pybindings_shared.h"

    WRAP_RANGE(Bel, conv_to_str<BelId>);
    WRAP_RANGE(Wire, conv_to_str<WireId>);
    WRAP_RANGE(AllPip, conv_to_str<PipId>);
    WRAP_RANGE(UphillPip, conv_to_str<PipId>);
    WRAP_RANGE(DownhillPip, conv_to_str<PipId>);
    WRAP_RANGE(BelPin, wrap_context<BelPin>);

    WRAP_MAP_UPTR(CellMap, "IdCellMap");
    WRAP_MAP_UPTR(NetMap, "IdNetMap");
    WRAP_MAP(HierarchyMap, wrap_context<HierarchicalCell &>, "HierarchyMap");
}

NEXTPNR_NAMESPACE_END

#endif // NO_PYTHON
