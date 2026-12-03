/*
 *  nextpnr -- Next Generation Place and Route
 *
 *  Copyright (C) 2018  Clifford Wolf <clifford@symbioticeda.com>
 *  Copyright (C) 2018-19  David Shah <david@symbioticeda.com>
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

#include <algorithm>
#include <boost/algorithm/string.hpp>
#include <boost/range/adaptor/reversed.hpp>
#include <cmath>
#include <cstring>
#include <fstream>
#include <queue>
#include "log.h"
#include "nextpnr.h"
#include "async_timing.h"
#include "placer1.h"
#include "placer_heap.h"
#include "router1.h"
#include "router2.h"
#include "timing.h"
#include "util.h"
#include "design_utils.h"

NEXTPNR_NAMESPACE_BEGIN

static std::pair<std::string, std::string> split_identifier_name(const std::string &name)
{
    size_t first_slash = name.find('/');
    NPNR_ASSERT(first_slash != std::string::npos);
    return std::make_pair(name.substr(0, first_slash), name.substr(first_slash + 1));
};

static std::pair<std::string, std::string> split_identifier_name_dot(const std::string &name)
{
    size_t first_dot = name.find('.');
    NPNR_ASSERT(first_dot != std::string::npos);
    return std::make_pair(name.substr(0, first_dot), name.substr(first_dot + 1));
};

// -----------------------------------------------------------------------

void IdString::initialize_arch(const BaseCtx *ctx)
{
#define X(t) initialize_add(ctx, #t, ID_##t);

#include "constids.inc"

#undef X
}

// -----------------------------------------------------------------------

static const ChipInfoPOD *get_chip_info(const RelPtr<ChipInfoPOD> *ptr) { return ptr->get(); }

Arch::Arch(ArchArgs args) : args(args)
{
    try {
        blob_file.open(args.chipdb);
        if (args.chipdb.empty() || !blob_file.is_open())
            log_error("Unable to read chipdb %s\n", args.chipdb.c_str());
        const char *blob = reinterpret_cast<const char *>(blob_file.data());
        chip_info = get_chip_info(reinterpret_cast<const RelPtr<ChipInfoPOD> *>(blob));
    } catch (...) {
        log_error("Unable to read chipdb %s\n", args.chipdb.c_str());
    }

    for (int i = 0; i < chip_info->extra_constids->bba_id_count; i++) {
        // log_info("%s %d\n", chip_info->extra_constids->bba_ids[i].get(), int(idstring_idx_to_str->size()));
        IdString::initialize_add(this, chip_info->extra_constids->bba_ids[i].get(),
                                 i + chip_info->extra_constids->known_id_count);
    }

    if (std::string(chip_info->name.get()).find("xc7") == 0)
        xc7 = true;
    else
        xc7 = false;

    tileStatus.resize(chip_info->num_tiles);
    for (int i = 0; i < chip_info->num_tiles; i++) {
        tileStatus[i].boundcells.resize(chip_info->tile_types[chip_info->tile_insts[i].type].num_bels);
        tileStatus[i].sitevariant.resize(chip_info->tile_insts[i].num_sites);
    }

    if (xc7)
        setup_pip_blacklist();
}

// -----------------------------------------------------------------------

std::string Arch::getChipName() const { return chip_info->name.get(); }

// -----------------------------------------------------------------------

IdString Arch::archArgsToId(ArchArgs args) const { return IdString(); }

// -----------------------------------------------------------------------

void Arch::setup_byname() const
{
    if (tile_by_name.empty()) {
        for (int i = 0; i < chip_info->num_tiles; i++) {
            tile_by_name[chip_info->tile_insts[i].name.get()] = i;
        }
    }

    if (site_by_name.empty()) {
        for (int i = 0; i < chip_info->num_tiles; i++) {
            auto &tile = chip_info->tile_insts[i];
            for (int j = 0; j < tile.num_sites; j++) {
                auto name = tile.site_insts[j].name.get();
                site_by_name[name] = std::make_pair(i, j);
            }
        }
    }
}

BelId Arch::getBelByName(IdString name) const
{
    BelId ret;

    setup_byname();

    auto split = split_identifier_name(name.str(this));
    if (site_by_name.count(split.first)) {
        int tile, site;
        std::tie(tile, site) = site_by_name.at(split.first);
        auto &tile_info = chip_info->tile_types[chip_info->tile_insts[tile].type];
        IdString belname = id(split.second);
        for (int i = 0; i < tile_info.num_bels; i++) {
            if (tile_info.bel_data[i].site == site && tile_info.bel_data[i].name == belname.index) {
                ret.tile = tile;
                ret.index = i;
                break;
            }
        }
    } else if (tile_by_name.count(split.first)) {
        // Guarded to match the site_by_name branch above. An unrecognised name --
        // a typo in a BEL attribute, most often -- used to reach .at() and throw
        // an uncaught std::out_of_range, aborting with a libc++ message and no
        // hint as to which cell was at fault. Returning an empty BelId instead
        // lets the caller's own diagnostic run: placer_heap.cc:386 already says
        // "No Bel named '<name>' located for this chip (processing BEL attribute
        // on '<cell>')", which is the message the user needs.
        int tile = tile_by_name.at(split.first);
        auto &tile_info = chip_info->tile_types[chip_info->tile_insts[tile].type];
        IdString belname = id(split.second);
        for (int i = 0; i < tile_info.num_bels; i++) {
            if (tile_info.bel_data[i].name == belname.index) {
                ret.tile = tile;
                ret.index = i;
                break;
            }
        }
    }

    return ret;
}

BelRange Arch::getBelsByTile(int x, int y) const
{
    BelRange br;

    br.b.cursor_tile = y * chip_info->width + x;
    br.e.cursor_tile = y * chip_info->width + x;
    br.b.cursor_index = 0;
    br.e.cursor_index = chip_info->tile_types[chip_info->tile_insts[br.b.cursor_tile].type].num_bels;
    br.b.chip = chip_info;
    br.e.chip = chip_info;
    if (br.e.cursor_index == -1)
        ++br.e.cursor_index;
    else
        ++br.e;
    return br;
}

WireId Arch::getBelPinWire(BelId bel, IdString pin) const
{
    WireId ret;

    NPNR_ASSERT(bel != BelId());

    const bool debug_this = false;

    int num_bel_wires = locInfo(bel).bel_data[bel.index].num_bel_wires;
    const BelWirePOD *bel_wires = locInfo(bel).bel_data[bel.index].bel_wires.get();

    if (debug_this) log_info("looking for pin %s in bel %s\n", pin.c_str(this), getBelName(bel).c_str(this));
    for (int i = 0; i < num_bel_wires; i++) {
        const char *wire_name;
        if (debug_this) {
            WireId tmp;
            tmp.tile = bel.tile;
            tmp.index = bel_wires[i].wire_index;
            wire_name = getWireName(tmp).c_str(this);
            log_info("check wire %s\n", wire_name);
        }

        if (bel_wires[i].port == pin.index) {
            if (debug_this) log_info("got wire %s\n", wire_name);
            return canonicalWireId(chip_info, bel.tile, bel_wires[i].wire_index);
        }
    }

    return ret;
}

PortType Arch::getBelPinType(BelId bel, IdString pin) const
{
    NPNR_ASSERT(bel != BelId());

    int num_bel_wires = locInfo(bel).bel_data[bel.index].num_bel_wires;
    const BelWirePOD *bel_wires = locInfo(bel).bel_data[bel.index].bel_wires.get();

    for (int i = 0; i < num_bel_wires; i++)
        if (bel_wires[i].port == pin.index)
            return PortType(bel_wires[i].type);

    return PORT_INOUT;
}

// -----------------------------------------------------------------------

WireId Arch::getWireByName(IdString name) const
{
    if (wire_by_name_cache.count(name))
        return wire_by_name_cache.at(name);
    WireId ret;
    setup_byname();

    const std::string &s = name.str(this);
    if (s.substr(0, 9) == "SITEWIRE/") {
        auto sp2 = split_identifier_name(s.substr(9));
        int tile, site;
        std::tie(tile, site) = site_by_name.at(sp2.first);
        auto &tile_info = chip_info->tile_types[chip_info->tile_insts[tile].type];
        IdString wirename = id(sp2.second);
        for (int i = 0; i < tile_info.num_wires; i++) {
            if (tile_info.wire_data[i].site == site && tile_info.wire_data[i].name == wirename.index) {
                ret.tile = tile;
                ret.index = i;
                break;
            }
        }
    } else {
        auto sp = split_identifier_name(s);
        int tile = tile_by_name.at(sp.first);
        auto &tile_info = chip_info->tile_types[chip_info->tile_insts[tile].type];
        IdString wirename = id(sp.second);
        for (int i = 0; i < tile_info.num_wires; i++) {
            if (tile_info.wire_data[i].site == -1 && tile_info.wire_data[i].name == wirename.index) {
                ret.tile = tile;
                ret.index = i;
                break;
            }
        }
    }

    wire_by_name_cache[name] = ret;

    return ret;
}

IdString Arch::getWireType(WireId wire) const { return IdString(wireIntent(wire)); }
std::vector<std::pair<IdString, std::string>> Arch::getWireAttrs(WireId wire) const
{
    return {{id("INTENT"), IdString(wireIntent(wire)).str(this)}};
}

// -----------------------------------------------------------------------

PipId Arch::getPipByName(IdString name) const
{
    if (pip_by_name_cache.count(name))
        return pip_by_name_cache.at(name);
    PipId ret;
    setup_byname();

    const std::string &s = name.str(this);
    if (s.substr(0, 8) == "SITEPIP/") {
        auto sp2 = split_identifier_name(s.substr(8));
        int tile, site;
        std::tie(tile, site) = site_by_name.at(sp2.first);
        auto &tile_info = chip_info->tile_types[chip_info->tile_insts[tile].type];
        auto sp3 = split_identifier_name(sp2.second);
        IdString belname = id(sp3.first), pinname = id(sp3.second);
        for (int i = 0; i < tile_info.num_pips; i++) {
            if (tile_info.pip_data[i].site == site && tile_info.pip_data[i].bel == belname.index &&
                tile_info.pip_data[i].extra_data == pinname.index) {
                ret.tile = tile;
                ret.index = i;
                break;
            }
        }
    } else {
        auto sp = split_identifier_name(s);
        int tile = tile_by_name.at(sp.first);
        auto &tile_info = chip_info->tile_types[chip_info->tile_insts[tile].type];

        auto spn = split_identifier_name_dot(sp.second);
        int fromwire = std::stoi(spn.first), towire = std::stoi(spn.second);

        for (int i = 0; i < tile_info.num_pips; i++) {
            if (tile_info.pip_data[i].site == -1 && tile_info.pip_data[i].src_index == fromwire &&
                tile_info.pip_data[i].dst_index == towire) {
                ret.tile = tile;
                ret.index = i;
                break;
            }
        }
    }

    pip_by_name_cache[name] = ret;

    return ret;
}

IdString Arch::getPipName(PipId pip) const
{
    NPNR_ASSERT(pip != PipId());
    const auto &loc_info  = locInfo(pip);
    const auto &pip_data  = loc_info.pip_data[pip.index];
    const auto &tile_inst = chip_info->tile_insts[pip.tile];
    auto site      = pip_data.site;
    auto bel       = pip_data.bel;

    if (site != -1 && pip_data.flags == PIP_SITE_INTERNAL && bel != -1) {
        return id(std::string("SITEPIP/") +
                    tile_inst.site_insts[site].name.get() +
                    std::string("/") + IdString(bel).str(this) + "/" +
                    IdString(loc_info.wire_data[pip_data.src_index].name).str(this));
    } else {
        return id(getWireName(getPipSrcWire(pip)).str(this) + "->" +
                  getWireName(getPipDstWire(pip)).str(this));
    }
}

void Arch::setup_pip_blacklist()
{
    for (int i = 0; i < chip_info->num_tiletypes; i++) {
        auto &td = chip_info->tile_types[i];
        std::string type = IdString(td.type).str(this);
        // Clock plumbing tiles with NO prjxray documentation at all (no
        // pip db, tilegrid bits:{}) -- any route through them is silently
        // unprogrammable and the clock dies in an unconfigured mux.
        // Proven on HW with the clk_wiz counter: nextpnr sent MMCM
        // CLKOUT0 -> BUFG via HCLK_CLB_CK_IN/CLK_FEED while Vivado's
        // golden uses the documented CLK_HROW CK_IN_R path.
        if (type == "HCLK_CLB" || boost::starts_with(type, "CLK_FEED") ||
            boost::starts_with(type, "HCLK_FEEDTHRU")) {
            for (int j = 0; j < td.num_pips; j++)
                blacklist_pips[td.type].insert(j);
            continue;
        }
        // LIOI (left HP-bank IOI): the pad's ONLY way to fabric is
        // through the ILOGIC (default config = transparent, matches
        // golden's zero bits), but two detours must be blocked:
        //  - IDELAY (unprogrammable IDELAY config; golden goes I0->ILOGIC_D)
        //  - I2GCLK (the clock-capable spine; golden only exits via the
        //    LOGIC_OUTS ppip for ordinary signals, and our boards have no
        //    left-bank clock-capable inputs)
        if (boost::starts_with(type, "LIOI") && !boost::starts_with(type, "LIOI3")) {
            for (int j = 0; j < td.num_pips; j++) {
                auto &pd = td.pip_data[j];
                std::string dest_name = IdString(td.wire_data[pd.dst_index].name).str(this);
                if ((boost::contains(dest_name, "IDELAY") && boost::contains(dest_name, "IDATAIN")) ||
                    boost::contains(dest_name, "I2GCLK"))
                    blacklist_pips[td.type].insert(j);
            }
        }
        // BUFGCTRL bel routethrus: the chipdb models I0/I1 -> O through the
        // global buffer as a pseudo-pip, and the router will happily pass a
        // clock through an UNUSED BUFG slot -- which emits no BUFGCTRL
        // config (IN_USE/CE/S), so the buffer never propagates on silicon,
        // and the unused-slot I-mux defaults collide with the route's IMUX
        // choice (fasm2frames FasmInconsistentBits).  A real BUFG cell
        // sources its O from the bel pin, never from this pseudo-pip.
        if (boost::starts_with(type, "CLK_BUFG_BOT_R") || boost::starts_with(type, "CLK_BUFG_TOP_R")) {
            for (int j = 0; j < td.num_pips; j++) {
                auto &pd = td.pip_data[j];
                std::string dest_name = IdString(td.wire_data[pd.dst_index].name).str(this);
                std::string src_name = IdString(td.wire_data[pd.src_index].name).str(this);
                if (boost::contains(src_name, "BUFGCTRL") &&
                    (boost::ends_with(src_name, "_I0") || boost::ends_with(src_name, "_I1")) &&
                    boost::contains(dest_name, "BUFGCTRL") && boost::ends_with(dest_name, "_O"))
                    blacklist_pips[td.type].insert(j);
            }
        }
        // BRAM address-cascade and FIFO-alias plumbing: the router uses the
        // inter-BRAM ADDR cascade muxes (CASCOUT/CASCINTOP, real bits) and
        // the FIFO36/FIFO18 address/data alias wires as shortcuts to fan
        // BRAM addresses/data between vertically adjacent tiles.  Vivado
        // never routes user nets this way (golden ethsoc has zero such
        // features) and the silicon behaviour of a cascade carrying a
        // foreign fanout is unproven -- top functional suspect for the
        // dark ethsoc R0 build.  Force golden-style INT fanout instead.
        if (boost::starts_with(type, "BRAM_L") || boost::starts_with(type, "BRAM_R")) {
            for (int j = 0; j < td.num_pips; j++) {
                auto &pd = td.pip_data[j];
                std::string dest_name = IdString(td.wire_data[pd.dst_index].name).str(this);
                std::string src_name = IdString(td.wire_data[pd.src_index].name).str(this);
                if (boost::contains(dest_name, "CASCOUT") || boost::contains(src_name, "CASCOUT") ||
                    boost::contains(dest_name, "CASCINTOP") || boost::contains(src_name, "CASCINTOP") ||
                    boost::contains(dest_name, "CASCINBOT") || boost::contains(src_name, "CASCINBOT"))
                    blacklist_pips[td.type].insert(j);
            }
        }
        // EXPERIMENT (NEXTPNR_PIP_BLACKLIST=<file>): forbid an explicit list
        // of pip types, one "TILETYPE.DST.SRC" per line -- the generic knob
        // for bisecting suspected-misencoded pips against hardware.
        if (const char *blf = getenv("NEXTPNR_PIP_BLACKLIST")) {
            static std::set<std::string> bl;
            static bool loaded = false;
            if (!loaded) {
                std::ifstream f(blf);
                std::string ln;
                while (std::getline(f, ln))
                    if (!ln.empty()) bl.insert(ln);
                loaded = true;
                log_info("pip blacklist: %d entries from %s\n", (int)bl.size(), blf);
            }
            for (int j = 0; j < td.num_pips; j++) {
                auto &pd = td.pip_data[j];
                std::string key = type + "." +
                    IdString(td.wire_data[pd.dst_index].name).str(this) + "." +
                    IdString(td.wire_data[pd.src_index].name).str(this);
                if (bl.count(key))
                    blacklist_pips[td.type].insert(j);
            }
        }
        // EXPERIMENT (NEXTPNR_NO_LONGLINES=1): avoid the LV/LH/LVB long
        // lines entirely.  They are non-directional pips whose reverse-
        // orientation segbits were never validated by a working Vivado
        // design (golden ibex/ethsoc drive long lines forward only) --
        // prime suspect for mis-encoded bits that break open-flow nets on
        // silicon while passing every DB-space audit.
        if (getenv("NEXTPNR_NO_LONGLINES") &&
            (boost::starts_with(type, "INT_L") || boost::starts_with(type, "INT_R"))) {
            for (int j = 0; j < td.num_pips; j++) {
                auto &pd = td.pip_data[j];
                std::string dn = IdString(td.wire_data[pd.dst_index].name).str(this);
                std::string sn = IdString(td.wire_data[pd.src_index].name).str(this);
                auto is_ll = [](const std::string &w) {
                    return boost::starts_with(w, "LV") || boost::starts_with(w, "LH") ||
                           boost::starts_with(w, "LVB");
                };
                if (is_ll(dn) || is_ll(sn))
                    blacklist_pips[td.type].insert(j);
            }
        }
        // PHASER/DQS plumbing: present in the chipdb graph but prjxray has
        // no bits for any of it -- the router used INT_DQS_IOTOPHASER as a
        // shortcut onto CMT CLK_IN wires and the clock died unprogrammed
        // (proven on HW with the clk_wiz counter).  No PHASER primitives are
        // supported anyway, so blacklist every pip touching those wires.
        for (int j = 0; j < td.num_pips; j++) {
            auto &pd = td.pip_data[j];
            std::string dest_name = IdString(td.wire_data[pd.dst_index].name).str(this);
            std::string src_name = IdString(td.wire_data[pd.src_index].name).str(this);
            if (boost::contains(dest_name, "PHASER") || boost::contains(src_name, "PHASER"))
                blacklist_pips[td.type].insert(j);
        }
        if (boost::starts_with(type, "HCLK_CMT")) {
            for (int j = 0; j < td.num_pips; j++) {
                auto &pd = td.pip_data[j];
                std::string dest_name = IdString(td.wire_data[pd.dst_index].name).str(this);
                std::string src_name  = IdString(td.wire_data[pd.src_index].name).str(this);
                if (boost::contains(dest_name, "FREQ_REF"))
                    blacklist_pips[td.type].insert(j);
                // prjxray has no segbits for the whole CK_IN<n> <- MUX_CLK_<m>
                // family (the 045-hclk-cmt-pips fuzzer solved CK_IN <- CCIO/
                // BUFHCLK/MUX_CLK_MMCM*/MUX_CLK_PLL* sources, but never the
                // numbered intermediate MUX_CLK_<m> hops), so any clock routed
                // through one is silently dropped by fasm2frames and the clock
                // dies there.  Seen on HW twice: a GT/SGMII refclk -> BUFG
                // transit through CK_IN0 <- MUX_CLK_8, and the ethsoc IP clocks
                // through CK_IN1 <- MUX_CLK_8 / CK_IN0 <- MUX_CLK_7 /
                // CK_IN10 <- MUX_CLK_5.  Blacklist the family so routing uses
                // the solved CMT pips instead (matching Vivado's paths).
                if (boost::contains(dest_name, "HCLK_CMT_CK_IN")) {
                    auto pos = src_name.find("HCLK_CMT_MUX_CLK_");
                    if (pos != std::string::npos) {
                        char next = src_name[pos + sizeof("HCLK_CMT_MUX_CLK_") - 1];
                        // Three combos solved 2026-06-11 by targeted specimens
                        // (see prjxray database FIXES.md): the GT MGT-spine
                        // taps used for quad-113 GT clocks.
                        bool solved =
                            (dest_name == "HCLK_CMT_CK_IN1" && src_name == "HCLK_CMT_MUX_CLK_8") ||
                            (dest_name == "HCLK_CMT_CK_IN0" && src_name == "HCLK_CMT_MUX_CLK_7") ||
                            (dest_name == "HCLK_CMT_CK_IN10" && src_name == "HCLK_CMT_MUX_CLK_5");
                        if (next >= '0' && next <= '9' && !solved)
                            blacklist_pips[td.type].insert(j);
                    }
                }
            }
        } else if (boost::starts_with(type, "CLK_HROW_TOP")) {
            for (int j = 0; j < td.num_pips; j++) {
                auto &pd = td.pip_data[j];
                std::string dest_name = IdString(td.wire_data[pd.dst_index].name).str(this);
                std::string src_name = IdString(td.wire_data[pd.src_index].name).str(this);

                // NOTE: the CK_BUFG_CASCIN->CK_BUFG_CASCO cascade pip is NOT
                // blacklisted.  Vivado's dedicated clock-input path for an
                // IBUFDS->BUFG net descends this cascade (CCIO -> CK_IN_R ->
                // CASCO -> CASCIN -> ... -> CK_MUXED -> BUFGCTRL.I0).
                // Blacklisting it left the BUFG input with only the fabric
                // CLK_BUFG_IMUX pip, which does not deliver a working clock
                // (dead BUFG, frozen design).  routeClock() binds this cascade
                // STRENGTH_LOCKED before the general router runs, so re-enabling
                // it cannot create a routing loop for ordinary nets.
                (void)src_name;
            }
        } else if (boost::starts_with(type, "HCLK_IOI")) {
            for (int j = 0; j < td.num_pips; j++) {
                auto &pd = td.pip_data[j];
                std::string dest_name = IdString(td.wire_data[pd.dst_index].name).str(this);
                std::string src_name = IdString(td.wire_data[pd.src_index].name).str(this);

                if (boost::contains(dest_name, "RCLK_BEFORE_DIV") &&
                    boost::contains(src_name, "IMUX"))
                    blacklist_pips[td.type].insert(j);
            }
        } else if (boost::contains(type, "IOI")) {
            for (int j = 0; j < td.num_pips; j++) {
                auto &pd = td.pip_data[j];
                std::string dest_name = IdString(td.wire_data[pd.dst_index].name).str(this);
                std::string src_name = IdString(td.wire_data[pd.src_index].name).str(this);

                if (boost::contains(dest_name, "CLKB") && boost::contains(src_name, "IMUX22"))
                    blacklist_pips[td.type].insert(j);
                if (boost::contains(dest_name, "OCLKB") && boost::contains(src_name, "IOI_OCLK_"))
                    blacklist_pips[td.type].insert(j);
                if (boost::contains(dest_name, "OCLKM") && boost::contains(src_name, "IMUX31"))
                    blacklist_pips[td.type].insert(j);
                if (boost::contains(dest_name, "_CLKDIV") && boost::contains(src_name, "IMUX8_"))
                    blacklist_pips[td.type].insert(j);
                if (boost::contains(type, "_SING") && dest_name == "IOI_ILOGIC0_CLK" && src_name == "IOI_LEAF_GCLK0")
                    blacklist_pips[td.type].insert(j);
            }
        } else if (boost::starts_with(type, "CMT_TOP_R")) {
            for (int j = 0; j < td.num_pips; j++) {
                auto &pd = td.pip_data[j];
                std::string dest_name = IdString(td.wire_data[pd.dst_index].name).str(this);
                std::string src_name = IdString(td.wire_data[pd.src_index].name).str(this);

                if (boost::contains(dest_name, "PLLOUT_CLK_FREQ_BB_REBUFOUT"))
                    blacklist_pips[td.type].insert(j);
                if (boost::contains(dest_name, "MMCM_CLK_FREQ_BB"))
                    blacklist_pips[td.type].insert(j);
            }
        }
    }
    // NEXTPNR_PIP_BLACKLIST_TILE=<file>: reserve individual pips in NAMED tile
    // instances (one "TILENAME.DST.SRC" per line), for pips whose config bit
    // collides with a live IOB config bit in the shared INT frame column.  Unlike
    // NEXTPNR_PIP_BLACKLIST (per tile TYPE) this forbids the pip in ONE tile only.
    if (const char *blf = getenv("NEXTPNR_PIP_BLACKLIST_TILE")) {
        if (tile_by_name.empty())
            for (int i = 0; i < chip_info->num_tiles; i++)
                tile_by_name[chip_info->tile_insts[i].name.get()] = i;
        std::ifstream f(blf);
        std::string ln;
        int n = 0;
        while (std::getline(f, ln)) {
            if (ln.empty() || ln[0] == '#')
                continue;
            auto d2 = ln.rfind('.');
            if (d2 == std::string::npos || d2 == 0)
                continue;
            auto d1 = ln.rfind('.', d2 - 1);
            if (d1 == std::string::npos)
                continue;
            std::string tname = ln.substr(0, d1);
            std::string dst = ln.substr(d1 + 1, d2 - d1 - 1);
            std::string src = ln.substr(d2 + 1);
            auto it = tile_by_name.find(tname);
            if (it == tile_by_name.end())
                continue;
            int ti = it->second;
            auto &td2 = chip_info->tile_types[chip_info->tile_insts[ti].type];
            for (int j = 0; j < td2.num_pips; j++) {
                auto &pd = td2.pip_data[j];
                if (IdString(td2.wire_data[pd.dst_index].name).str(this) == dst &&
                    IdString(td2.wire_data[pd.src_index].name).str(this) == src) {
                    blacklist_pip_instances[ti].insert(j);
                    ++n;
                }
            }
        }
        log_info("pip blacklist (per-tile-instance): %d pips from %s\n", n, blf);
    }
}

IdString Arch::getPipType(PipId pip) const { return id("PIP"); }

std::vector<std::pair<IdString, std::string>> Arch::getPipAttrs(PipId pip) const { return {}; }

// -----------------------------------------------------------------------

std::vector<IdString> Arch::getBelPins(BelId bel) const
{
    std::vector<IdString> ret;
    NPNR_ASSERT(bel != BelId());

    int num_bel_wires = locInfo(bel).bel_data[bel.index].num_bel_wires;
    const BelWirePOD *bel_wires = locInfo(bel).bel_data[bel.index].bel_wires.get();

    for (int i = 0; i < num_bel_wires; i++) {
        IdString id;
        id.index = bel_wires[i].port;
        ret.push_back(id);
    }

    return ret;
}

BelId Arch::getBelByLocation(Loc loc) const
{
    BelId bi;
    if (loc.x >= chip_info->width || loc.y >= chip_info->height)
        return BelId();
    bi.tile = (loc.y * chip_info->width + loc.x);
    auto &li = locInfo(bi);
    for (int i = 0; i < li.num_bels; i++) {
        if (li.bel_data[i].z == loc.z) {
            bi.index = i;
            return bi;
        }
    }
    return BelId();
}

std::vector<std::pair<IdString, std::string>> Arch::getBelAttrs(BelId bel) const { return {}; }

// -----------------------------------------------------------------------

delay_t Arch::estimateDelay(WireId src, WireId dst, bool debug) const
{
    if (src == dst)
        return 0;
    int src_x, src_y, dst_x, dst_y;
    int src_intent = wireIntent(src); // , dst_intent = wireIntent(dst);
    // if (src_intent == ID_PSEUDO_GND || dst_intent == ID_PSEUDO_VCC)
    //    return 500;
    int dst_tile = dst.tile == -1 ? chip_info->nodes[dst.index].tile_wires[0].tile : dst.tile;
    int src_tile = src.tile == -1 ? chip_info->nodes[src.index].tile_wires[0].tile : src.tile;

    if (sink_locs.count(dst)) {
        dst_x = sink_locs.at(dst).x;
        dst_y = sink_locs.at(dst).y;
        if (src_tile == dst_tile || (sink_locs.count(src) && (sink_locs.at(dst) == sink_locs.at(src)))) {
            return 1000;
        }
    } else if (dst.tile != -1 && chip_info->tile_insts[dst.tile].num_sites > 0) {
        auto &site = chip_info->tile_insts[dst.tile].site_insts[wireInfo(dst).site != -1 ? wireInfo(dst).site : 0];
        if (site.inter_x != -1) {
            dst_x = site.inter_x;
            dst_y = site.inter_y;
        } else {
            dst_x = dst.tile % chip_info->width;
            dst_y = dst.tile / chip_info->width;
        }
    } else {
        dst_x = dst_tile % chip_info->width;
        dst_y = dst_tile / chip_info->width;
    }

    if (src.tile == -1) {
        if (src_intent == ID_PSEUDO_GND || src_intent == ID_PSEUDO_VCC) {
            if (gnd_glbl == IdString()) {
                gnd_glbl = id("PSEUDO_GND_WIRE_GLBL");
                gnd_row = id("PSEUDO_GND_WIRE_ROW");
                vcc_glbl = id("PSEUDO_VCC_WIRE_GLBL");
                vcc_row = id("PSEUDO_VCC_WIRE_ROW");
            }
            if (debug)
                log_info("%s %d %d\n", IdString(wireInfo(src).name).c_str(this), wireInfo(src).name, gnd_glbl.index);
            if (wireInfo(src).name == gnd_glbl.index || wireInfo(src).name == vcc_glbl.index)
                return 15000;

            src_x = src_tile % chip_info->width;
            src_y = src_tile / chip_info->width;
            if (wireInfo(src).name == gnd_row.index || wireInfo(src).name == vcc_row.index)
                src_x = chip_info->width / 2;
        } else {
            auto &src_n = chip_info->nodes[src.index];
            src_x = -1;
            src_y = -1;
            for (int i = 0; i < std::min(200, src_n.num_tile_wires); i++) {
                // Approximate the nearest location to dest
                int ti = src_n.tile_wires[i].tile;
                auto &tw = chip_info->tile_types[chip_info->tile_insts[ti].type].wire_data[src_n.tile_wires[i].index];
                if (tw.num_downhill == 0 && src_intent != ID_NODE_PINFEED)
                    continue;
                int tix = ti % chip_info->width, tiy = ti / chip_info->width;
                if (src_x == -1 || std::abs(tix - dst_x) < std::abs(src_x - dst_x))
                    src_x = tix;
                if (src_y == -1 || std::abs(tiy - dst_y) < std::abs(src_y - dst_y))
                    src_y = tiy;
            }
            if (src_x == -1) {
                src_x = chip_info->nodes[src.index].tile_wires[0].tile % chip_info->width;
                src_y = chip_info->nodes[src.index].tile_wires[0].tile / chip_info->width;
            }
        }

    } else if (src.tile != -1 && chip_info->tile_insts[src.tile].num_sites > 0) {
        auto &site = chip_info->tile_insts[src.tile].site_insts[wireInfo(src).site != -1 ? wireInfo(src).site : 0];
        if (site.inter_x != -1) {
            src_x = site.inter_x;
            src_y = site.inter_y;
        } else {
            src_x = src.tile % chip_info->width;
            src_y = src.tile / chip_info->width;
        }
    } else {
        src_x = src_tile % chip_info->width;
        src_y = src_tile / chip_info->width;
    }
    if (debug)
        log_info("    src (%d, %d) dst (%d, %d)\n", src_x, src_y, dst_x, dst_y);
    /*
        delay_t base = 150 * std::min(std::abs(dst_x - src_x), 30) + 40 * std::max(std::abs(dst_x - src_x) - 30, 0)
                +  150 * std::min(std::abs(dst_y - src_y), 10) + 60 * std::max(std::abs(dst_y - src_y)  - 10, 0)
                + 500;
        auto &srci = wireInfo(src);*/
    /*
    if (srci.intent == ID_NODE_HLONG || srci.intent == ID_NODE_VLONG)
        base -= 180;
    if (srci.intent == ID_NODE_HQUAD || srci.intent == ID_NODE_VQUAD || srci.intent == ID_NODE_DOUBLE)
        base -= 120;
    */
    delay_t base = 30 * std::min(std::abs(dst_x - src_x), 18) + 10 * std::max(std::abs(dst_x - src_x) - 18, 0) +
                   60 * std::min(std::abs(dst_y - src_y), 6) + 20 * std::max(std::abs(dst_y - src_y) - 6, 0) + 300;

    if (xc7)
        base = (base * 3) / 2;

    if (sink_locs.count(dst))
        base += 1000;
    if (src_intent == ID_NODE_PINFEED && dst_x == src_x && dst_y == src_y)
        base -= 200;
    else if ((src_intent == ID_NODE_LOCAL || src_intent == ID_NODE_PINBOUNCE) && dst_x == src_x && dst_y == src_y)
        base -= 100;
    if (src_intent == ID_NODE_CLE_OUTPUT)
        base -= 80;

    return base;
}

ArcBounds Arch::getRouteBoundingBox(WireId src, WireId dst) const
{
    int dst_tile = dst.tile == -1 ? chip_info->nodes[dst.index].tile_wires[0].tile : dst.tile;
    int src_tile = src.tile == -1 ? chip_info->nodes[src.index].tile_wires[0].tile : src.tile;

    int x0, x1, y0, y1;
    x0 = src_tile % chip_info->width;
    x1 = x0;
    y0 = src_tile / chip_info->width;
    y1 = y0;
    auto expand = [&](int x, int y) {
        x0 = std::min(x0, x);
        x1 = std::max(x1, x);
        y0 = std::min(y0, y);
        y1 = std::max(y1, y);
    };

    expand(dst_tile % chip_info->width, dst_tile / chip_info->width);

    if (source_locs.count(src))
        expand(source_locs.at(src).x, source_locs.at(src).y);

    if (sink_locs.count(dst)) {
        expand(sink_locs.at(dst).x, sink_locs.at(dst).y);
    } else if (dst.tile != -1 && chip_info->tile_insts[dst.tile].num_sites > 0) {
        auto &site = chip_info->tile_insts[dst.tile].site_insts[wireInfo(dst).site != -1 ? wireInfo(dst).site : 0];
        if (site.inter_x != -1) {
            expand(site.inter_x, site.inter_y);
        }
    }

    if (src.tile != -1 && chip_info->tile_insts[src.tile].num_sites > 0) {
        auto &site = chip_info->tile_insts[dst.tile].site_insts[wireInfo(dst).site != -1 ? wireInfo(dst).site : 0];
        if (site.inter_x != -1) {
            expand(site.inter_x, site.inter_y);
        }
    }
    return {x0, y0, x1, y1};
}

delay_t Arch::getBoundingBoxCost(WireId src, WireId dst, int distance) const
{
    int src_intent = wireIntent(src);
    if (src.tile == -1 && (src_intent == ID_PSEUDO_GND || src_intent == ID_PSEUDO_VCC))
        return 0;
    if (distance < 5)
        return 0;
    return (distance - 5) * 0;
}

delay_t Arch::getWireRipupDelayPenalty(WireId wire) const
{
    if (wireIntent(wire) == ID_NODE_PINFEED)
        return (3 * getRipupDelayPenalty()) / 2;
    else
        return getRipupDelayPenalty();
}

delay_t Arch::predictDelay(const NetInfo *net_info, const PortRef &sink) const
{
    // asyncfpga3 npnr: with an event-graph template (NEXTPNR_ASYNC_GRAPH) the placers' delay estimate is the judge's
    // (prjxray Elmore at the flow column, fitted on the distance between slices and the fanout; async_timing.cc), so
    // the SA refiner's timing cost and the cycle-time criticality price a move alike.  NEXTPNR_ASYNC_PREDICT=0 keeps
    // the native estimate.
    static const bool async_predict = []() {
        const char *p = getenv("NEXTPNR_ASYNC_PREDICT");
        return p != nullptr ? atoi(p) != 0 : async_timing_requested();
    }();
    if (async_predict) {
        double e = async_wire_estimate(getCtx(), net_info, sink);
        if (e >= 0)
            return delay_t(e);
    }
    return predictDelayNative(net_info, sink);
}

delay_t Arch::predictDelayNative(const NetInfo *net_info, const PortRef &sink) const
{
    if (net_info->driver.cell == nullptr || net_info->driver.cell->bel == BelId() || sink.cell->bel == BelId())
        return 0;
    int src_x = net_info->driver.cell->bel.tile % chip_info->width,
        src_y = net_info->driver.cell->bel.tile / chip_info->width;

    int dst_x = sink.cell->bel.tile % chip_info->width, dst_y = sink.cell->bel.tile / chip_info->width;

    if (net_info->driver.cell->bel.tile == sink.cell->bel.tile) {
        Loc dl = getBelLocation(net_info->driver.cell->bel), sl = getBelLocation(sink.cell->bel);
        if ((dl.z >> 4) == (sl.z >> 4))
            return 0;
        else if ((dl.z & 0xF) == BEL_FF2)
            return 700; // penalize FF2 as it makes routing harder
        else
            return 150;
    } else {
        delay_t base = 30 * std::min(std::abs(dst_x - src_x), 18) + 10 * std::max(std::abs(dst_x - src_x) - 18, 0) +
                       60 * std::min(std::abs(dst_y - src_y), 6) + 20 * std::max(std::abs(dst_y - src_y) - 6, 0) + 300;

        if (xc7)
            base = (base * 3) / 2;
        return base;
    }
}

bool Arch::getBudgetOverride(const NetInfo *net_info, const PortRef &sink, delay_t &budget) const { return false; }

// -----------------------------------------------------------------------

bool Arch::place()
{
    std::string placer = str_or_default(settings, id("placer"), defaultPlacer);
    // asyncfpga3 npnr: NEXTPNR_PLACER=heap|sa overrides the command line's placer (the flow's command line is fixed)
    if (const char *e = getenv("NEXTPNR_PLACER"))
        if (*e)
            placer = e;

    if (placer == "heap") {
        PlacerHeapCfg cfg(getCtx());
        cfg.criticalityExponent = 7;
        // asyncfpga3 npnr: NEXTPNR_HEAP_CRIT_EXP / NEXTPNR_HEAP_TIMING_WEIGHT (defaults 7 / 10): a B2B arc's weight is
        // multiplied by 1 + weight * crit^exp
        if (const char *e = getenv("NEXTPNR_HEAP_CRIT_EXP"))
            cfg.criticalityExponent = atoi(e);
        if (const char *e = getenv("NEXTPNR_HEAP_TIMING_WEIGHT"))
            cfg.timingWeight = atoi(e);
        cfg.ioBufTypes.insert(id("IOB_IBUFCTRL"));
        cfg.ioBufTypes.insert(id("IOB_OUTBUF"));
        cfg.ioBufTypes.insert(id_PSEUDO_GND);
        cfg.ioBufTypes.insert(id_PSEUDO_VCC);
        cfg.alpha = 0.08;
        cfg.beta = 0.4;
        cfg.placeAllAtOnce = true;
        cfg.hpwl_scale_x = 1;
        cfg.hpwl_scale_y = 2;
        cfg.spread_scale_x = 2;
        cfg.spread_scale_y = 1;
        // Congestion-reduction knobs, env-adjustable.  The HeAP cut-spreader
        // treats a region as over-used (and spreads cells out of it) once its
        // occupancy exceeds beta*capacity.  LOWERING beta lowers the target
        // density, so cells spread further and leave more free bels/routing
        // tracks per region -- trading wirelength/timing for routability on
        // designs the default placement leaves unroutable (e.g. the dsr_0_ /
        // txu_iLast hard arcs).  spread_scale_{x,y} = how aggressively an
        // over-used region is grown each spreading pass.
        //   NEXTPNR_PLACER_BETA   (default 0.4; try 0.2-0.3 to de-congest)
        //   NEXTPNR_SPREAD_SCALE_X / _Y  (defaults 2 / 1)
        //   NEXTPNR_PLACER_ALPHA  (solver/spread blend, default 0.08)
        if (const char *e = getenv("NEXTPNR_PLACER_BETA"))
            cfg.beta = float(atof(e));
        if (const char *e = getenv("NEXTPNR_SPREAD_SCALE_X"))
            cfg.spread_scale_x = atoi(e);
        if (const char *e = getenv("NEXTPNR_SPREAD_SCALE_Y"))
            cfg.spread_scale_y = atoi(e);
        if (const char *e = getenv("NEXTPNR_PLACER_ALPHA"))
            cfg.alpha = float(atof(e));
        log_info("HeAP congestion knobs: beta=%.3f spread_scale=%d,%d alpha=%.3f\n",
                 cfg.beta, cfg.spread_scale_x, cfg.spread_scale_y, cfg.alpha);
        cfg.netShareWeight = 0.2;
        cfg.solverTolerance = 0.6e-6;
        cfg.cellGroups.emplace_back();
        cfg.cellGroups.back().insert(id_SLICE_LUTX);
        cfg.cellGroups.back().insert(id_SLICE_FFX);
        cfg.cellGroups.back().insert(id_CARRY8);
        if (!placer_heap(getCtx(), cfg))
            return false;
        async_refine(getCtx());
        async_period(getCtx(), "after placement");
    } else if (placer == "sa") {
        if (!placer1(getCtx(), Placer1Cfg(getCtx())))
            return false;
    } else {
        log_error("US+ architecture does not support placer '%s'\n", placer.c_str());
    }
    fixupPlacement();
    getCtx()->attrs[getCtx()->id("step")] = std::string("place");
    archInfoToAttributes();
    return true;
}

void Arch::routeVcc()
{
    // Route BOTH constant pseudo-nets (Vcc and Gnd) through their real bridge
    // pips before the main router, so fasm.cc emits the const distribution and
    // silicon actually gets the constants.  (Originally Vcc-only + router1-only;
    // Gnd was left to defaults, which floated address-path const-0 inputs high
    // -> corrupt PC = 0x..fff0.)  Per-sink uphill BFS to the const backbone,
    // BOUNDED and terminating at ANY PSEUDO_VCC/GND-intent wire (the tile's
    // local row/global pseudo wire, a few hops above VCC_WIRE/GND_WIRE) instead
    // of traversing the whole pseudo network to the single bound source -> no
    // O(device) stall.  Real sink-side bridge pips get bound + emitted to FASM.
    const int iter_max = 50000;
    std::vector<std::pair<IdString, int>> cnets = {
        { id("$PACKER_VCC_NET"), ID_PSEUDO_VCC },
        { id("$PACKER_GND_NET"), ID_PSEUDO_GND },
    };
    // Record GND sinks the backbone fill can't reach, so a second pass can drive
    // them from a local LUT1(INIT=0) instead (see pack_carry_xc7.cc).  One line
    // per holdout: "<cell> <port>" (e.g. "mem_addr_reg_13__i_2 DI0").
    std::ofstream holdout_out;
    if (const char *hf = getenv("NEXTPNR_GND_HOLDOUT_FILE"))
        holdout_out.open(hf);
    for (auto &cn : cnets) {
        if (!nets.count(cn.first))
            continue;
        NetInfo *net = nets[cn.first].get();
        int pseudo_intent = cn.second;
        log_info("Routing %s connections...\n", cn.first.c_str(this));
        WireId src = getCtx()->getNetinfoSourceWire(net);
        if (src != WireId())
            bindWire(src, net, STRENGTH_STRONG);
        int unrouted = 0, max_iter_seen = 0;
        for (auto &usr : net->users) {
            std::queue<WireId> visit;
            std::unordered_map<WireId, PipId> backtrace;
            WireId dest = WireId();
            WireId sink = getCtx()->getNetinfoSinkWire(net, usr);
            if (sink == WireId())
                log_error("Pin '%s' of bel '%s' has no associated wire\n", usr.port.c_str(this), nameOfBel(usr.cell->bel));
            visit.push(sink);
            int iter = 0;
            while (!visit.empty() && iter < iter_max) {
                ++iter;
                WireId curr = visit.front();
                visit.pop();
                if (getBoundWireNet(curr) == net || wireIntent(curr) == pseudo_intent) {
                    dest = curr;
                    break;
                }
                // Don't route the const net THROUGH a wire owned by a signal net
                // (e.g. the frozen macro's locked routing) -- the old code only
                // vetted src wires, so a signal-owned dst wire slipped into the
                // path and tripped bindWire's wire-ownership assert.
                if (getBoundWireNet(curr) != nullptr)
                    continue;
                for (auto uh : getPipsUphill(curr)) {
                    if (!checkPipAvail(uh))
                        continue;
                    WireId s = getPipSrcWire(uh);
                    if (backtrace.count(s))
                        continue;
                    if (!checkWireAvail(s) && getBoundWireNet(s) != net)
                        continue;
                    backtrace[s] = uh;
                    visit.push(s);
                }
            }
            if (iter > max_iter_seen)
                max_iter_seen = iter;
            if (dest == WireId()) {
                ++unrouted;
                if (getenv("NEXTPNR_LOG_CONST_HOLDOUTS"))
                    log_info("    %s HOLDOUT: %s.%s (bel %s)\n", cn.first.c_str(this),
                             usr.cell->name.c_str(this), usr.port.c_str(this),
                             nameOfBel(usr.cell->bel));
                // GND holdouts only: a local LUT1(INIT=0) can replace these.
                if (holdout_out.is_open() && cn.second == ID_PSEUDO_GND)
                    holdout_out << usr.cell->name.c_str(this) << " "
                                << usr.port.c_str(this) << "\n";
                continue;
            }
            while (backtrace.count(dest)) {
                auto uh = backtrace[dest];
                dest = getPipDstWire(uh);
                if (getBoundWireNet(dest) == nullptr)
                    bindWire(dest, net, STRENGTH_STRONG);
                if (getBoundPipNet(uh) == nullptr)
                    bindPip(uh, net, STRENGTH_STRONG);
            }
        }
        log_info("    %s: %d/%d sinks bridged (%d left to main router; max BFS %d)\n",
                 cn.first.c_str(this), int(net->users.size()) - unrouted, int(net->users.size()),
                 unrouted, max_iter_seen);
    }
}

// Constant sinks that routeVcc() left unrouted.
//
// routeVcc() runs AFTER the main router, as a fill: it may use only the wires
// the signal nets left free, and a sink its BFS has not reached within 50000
// wires is skipped -- "left to main router", but in the router2 flow no router
// runs after it, so the sink stays unrouted and nothing else says so.  The
// BFS walks uphill through every free wire, general interconnect included,
// so near a congested tile (both GFANs, the tile's GND_WIRE taps, held by
// signals) the bound is spent before it reaches a constant source that is
// further away: a neighbour's GFAN through bounce wires, or an empty slice's
// A-LUT output (the chipdb's CONST_DRIVER pip; an unconfigured LUT is INIT 0)
// over ordinary wires.  On the die an IMUX or BYP_ALT with no pip set reads
// VCC through its default ppip, and a slice FF's D input mux with no bit set
// selects nothing.
//
// For an ordinary LUT input on GND that is harmless: fixupRouting() drops the
// X_ORIG_PORT mapping of a pin that no permutation pip reached (in any tile
// where some permutation pip is used), so get_lut_init() evaluates the INIT
// with that logical input at 0, GND's value.  Likewise a FF's SR on GND or CE
// on VCC (SRUSEDMUX / CEUSEDMUX off), a CARRY4 CIN / CYINIT (PRECYINIT.C0 /
// C1), an F7/F8 select on VCC (the BYP default) and the CLK / CE / RST of a
// DSP48E1 with no register on need no route.  Every other
// constant pin needs its constant physically there: an F7/F8 select tied to
// GND reads 1 and passes the other input; a GND-D flop latches whatever its
// unconfigured FFMUX gives.  Those are routed here, in two steps:
//   1. routeVcc()'s own search (free wires, ending on a wire of the constant
//      net or a fabric pseudo-constant wire) without its 50k-wire bound;
//   2. failing that, the path with the fewest wires that signal nets hold
//      (router2's STRENGTH_WEAK wires; never a net's root wire, a LOCKED /
//      FIXED / clock wire or the other constant).  Those nets' branches through
//      the path are ripped up, the constant is bound, and every sink the
//      rip-up disconnected is re-routed through free wires (least pip delay to
//      the net's remaining tree).  If one cannot be, everything is restored, the
//      sink is reported, and the pass ends in log_error (no bitstream).
// Nothing here moves a cell, and step 1 touches no signal net.  A design with
// no such holdout is not touched at all: its routing, SDF and FASM are
// byte-identical to a build without this pass.
static bool const_sink_needs_route(Context *ctx, const NetInfo *net, const PortRef &usr,
                                   const std::unordered_set<int> &perm_tiles)
{
    const CellInfo *ci = usr.cell;
    const std::string port = usr.port.str(ctx);
    bool vcc = (net->name == ctx->id("$PACKER_VCC_NET"));
    if (ci->type == ctx->id("SLICE_LUTX")) {
        std::string t = str_or_default(ci->attrs, ctx->id("X_ORIG_TYPE"), "");
        bool plain_lut = boost::starts_with(t, "LUT");
        bool lut_pin = port.size() == 2 && port[0] == 'A' && port[1] >= '1' && port[1] <= '6';
        if (!(plain_lut && lut_pin))
            return true;
        // fixupRouting() drops the X_ORIG_PORT of a pin no permutation pip reached -- but only in a tile where some
        // permutation pip is used; get_lut_init() then reads that logical input as 0.  Elsewhere the mapping stays
        // and the INIT reads the pin, which on the die is the IMUX default, 1.  So an unrouted GND pin is right iff
        // its tile has a permutation pip, an unrouted VCC pin iff it has none.
        return perm_tiles.count(ci->bel.tile) ? vcc : !vcc;
    }
    if (ci->type == ctx->id("SELMUX2_1") && port == "S0" && vcc)
        return false; // an F7/F8 select is a BYP pin: with no pip set it reads VCC through BYP_ALT's default ppip
    if (ci->type == ctx->id("SLICE_FFX")) {
        if (port == "SR" && !vcc)
            return false;
        if (port == "CE" && vcc)
            return false;
        return true;
    }
    if (ci->type == ctx->id("CARRY4") && (port == "CIN" || port == "CYINIT"))
        return false;
    if (ci->type == ctx->id("DSP48E1_DSP48E1") &&
        (port == "CLK" || boost::starts_with(port, "CE") || boost::starts_with(port, "RST"))) {
        // A DSP48E1 with every register off reads neither its CLK nor its CE* / RST*: an unrouted constant there
        // (a combinational multiply's CLK on GND, say) changes nothing.  A register parameter the netlist does not
        // set is on (1), as write_dsp_cell() reads it.
        for (const char *r : {"AREG", "ACASCREG", "BREG", "BCASCREG", "CREG", "DREG", "ADREG", "MREG", "PREG",
                              "INMODEREG", "OPMODEREG", "ALUMODEREG", "CARRYINREG", "CARRYINSELREG"})
            if (int_or_default(ci->params, ctx->id(r), 1) != 0)
                return true;
        return false;
    }
    return true;
}

void Arch::repairConstSinks()
{
    int n_holdout = 0, n_folded = 0, n_free = 0, n_ripped = 0, n_failed = 0;
    const int max_visit = 5000000;
    const delay_t rip_cost = 1000000;
    // Test only: NEXTPNR_CONST_REPAIR_TEST=ripup skips step 1 and makes step 2 PREFER signal wires (a free hop costs
    // what a ripped one normally does), so the rip-up / re-route / restore machinery runs on any holdout.
    const bool test_ripup = getenv("NEXTPNR_CONST_REPAIR_TEST") && std::string(getenv("NEXTPNR_CONST_REPAIR_TEST")) == "ripup";
    std::unordered_set<int> perm_tiles; // tiles with a bound LUT permutation pip (as fixupRouting() finds them)
    bool have_perm_tiles = false;
    for (auto cn : {id("$PACKER_GND_NET"), id("$PACKER_VCC_NET")}) {
        if (!nets.count(cn))
            continue;
        NetInfo *net = nets.at(cn).get();
        int pseudo = (cn == id("$PACKER_VCC_NET")) ? ID_PSEUDO_VCC : ID_PSEUDO_GND;
        auto is_src = [&](WireId w) {
            if (getBoundWireNet(w) == net)
                return true;
            if (wireIntent(w) != pseudo)
                return false;
            // a pseudo-constant SITEWIRE would make a route of site pips only, which the FASM never emits
            return !boost::starts_with(getWireName(w).str(this), "SITEWIRE");
        };
        auto usable = [&](PipId uh) {
            return !usp_pip_hard_unavail(uh) && locInfo(uh).pip_data[uh.index].flags != PIP_LUT_ROUTETHRU;
        };
        // A wire a signal net may give up: bound by router2 (WEAK), driven by a pip (not the net's source wire),
        // not a constant net.
        auto rippable = [&](WireId w) -> NetInfo * {
            NetInfo *o = getBoundWireNet(w);
            if (o == nullptr || o == net || o->name == id("$PACKER_GND_NET") || o->name == id("$PACKER_VCC_NET"))
                return nullptr;
            auto &pm = o->wires.at(w);
            if (pm.pip == PipId() || pm.strength != STRENGTH_WEAK)
                return nullptr;
            return o;
        };
        for (auto &usr : net->users) {
            WireId sink = getCtx()->getNetinfoSinkWire(net, usr);
            if (sink == WireId() || getBoundWireNet(sink) == net)
                continue;
            ++n_holdout;
            if (!have_perm_tiles) {
                for (auto &np : nets)
                    for (auto &nw : np.second->wires)
                        if (nw.second.pip != PipId() &&
                            locInfo(nw.second.pip).pip_data[nw.second.pip.index].flags == PIP_LUT_PERMUTATION)
                            perm_tiles.insert(nw.second.pip.tile);
                have_perm_tiles = true;
            }
            if (!const_sink_needs_route(getCtx(), net, usr, perm_tiles)) {
                ++n_folded;
                continue;
            }
            // 1. free wires only, routeVcc()'s rules, no 50k bound
            std::unordered_map<WireId, PipId> back; // wire -> the pip towards the sink
            std::queue<WireId> q;
            WireId found;
            q.push(sink);
            back[sink] = PipId();
            int visits = 0;
            if (getBoundWireNet(sink) == nullptr && !test_ripup) {
                while (!q.empty() && visits++ < max_visit) {
                    WireId w = q.front();
                    q.pop();
                    if (w != sink && is_src(w)) {
                        found = w;
                        break;
                    }
                    if (getBoundWireNet(w) != nullptr && w != sink)
                        continue;
                    for (auto uh : getPipsUphill(w)) {
                        if (!usable(uh) || !checkPipAvail(uh))
                            continue;
                        WireId s = getPipSrcWire(uh);
                        if (back.count(s))
                            continue;
                        if (!checkWireAvail(s) && getBoundWireNet(s) != net)
                            continue;
                        back[s] = uh;
                        q.push(s);
                    }
                }
            }
            if (found != WireId()) {
                for (WireId w = found; back.at(w) != PipId();) {
                    PipId p = back.at(w);
                    w = getPipDstWire(p);
                    bindPip(p, net, STRENGTH_STRONG);
                }
                ++n_free;
                log_info("    %s sink %s.%s (bel %s): routed through free wires\n", cn.c_str(this),
                         nameOf(usr.cell), usr.port.c_str(this), nameOfBel(usr.cell->bel));
                continue;
            }
            // 2. fewest signal-held wires: Dijkstra, a free hop costs 1, a hop onto a rippable wire rip_cost
            struct QE
            {
                delay_t cost;
                int seq;
                WireId w;
                bool operator<(const QE &o) const { return cost != o.cost ? cost > o.cost : seq > o.seq; }
            };
            std::priority_queue<QE> pq;
            std::unordered_map<WireId, std::pair<delay_t, PipId>> best;
            int seq = 0;
            best[sink] = {0, PipId()};
            pq.push({0, seq++, sink});
            visits = 0;
            while (!pq.empty() && visits++ < max_visit) {
                QE e = pq.top();
                pq.pop();
                if (e.cost != best.at(e.w).first)
                    continue;
                if (e.w != sink && is_src(e.w)) {
                    found = e.w;
                    break;
                }
                for (auto uh : getPipsUphill(e.w)) {
                    if (!usable(uh))
                        continue;
                    NetInfo *pn = getBoundPipNet(uh);
                    if (pn != nullptr && !(pn == getBoundWireNet(e.w) && rippable(e.w) == pn))
                        continue;
                    WireId s = getPipSrcWire(uh);
                    delay_t c = e.cost + 1;
                    bool rip = false;
                    if (!checkWireAvail(s) && getBoundWireNet(s) != net) {
                        if (rippable(s) == nullptr)
                            continue;
                        rip = true;
                    }
                    if (rip != test_ripup)
                        c += rip_cost;
                    auto it = best.find(s);
                    if (it != best.end() && it->second.first <= c)
                        continue;
                    best[s] = {c, uh};
                    pq.push({c, seq++, s});
                }
            }
            if (found == WireId()) {
                ++n_failed;
                log_warning("%s sink %s.%s (bel %s, wire %s): no path to a constant source even with rip-up; the "
                            "pin reads its interconnect default on the die\n",
                            cn.c_str(this), nameOf(usr.cell), usr.port.c_str(this), nameOfBel(usr.cell->bel),
                            nameOfWire(sink));
                continue;
            }
            std::vector<PipId> path; // source side first
            for (WireId w = found; best.at(w).second != PipId();) {
                PipId p = best.at(w).second;
                path.push_back(p);
                w = getPipDstWire(p);
            }
            // the signal nets holding wires of the path, and the branch of each below those wires
            std::vector<NetInfo *> victims;
            std::unordered_map<NetInfo *, std::vector<WireId>> conflict;
            for (PipId p : path)
                for (WireId w : {getPipSrcWire(p), getPipDstWire(p)}) {
                    NetInfo *o = rippable(w);
                    if (o == nullptr)
                        continue;
                    if (!conflict.count(o))
                        victims.push_back(o);
                    if (std::find(conflict[o].begin(), conflict[o].end(), w) == conflict[o].end())
                        conflict[o].push_back(w);
                }
            size_t conflict_wires = 0;
            for (auto &cw : conflict)
                conflict_wires += cw.second.size();
            struct Saved
            {
                NetInfo *n;
                WireId w;
                PipMap pm;
            };
            std::vector<Saved> saved;
            std::vector<std::pair<NetInfo *, PortRef>> lost;
            for (NetInfo *o : victims) {
                std::unordered_map<WireId, std::vector<WireId>> below;
                for (auto &nw : o->wires)
                    if (nw.second.pip != PipId())
                        below[getPipSrcWire(nw.second.pip)].push_back(nw.first);
                std::unordered_set<WireId> branch;
                std::vector<WireId> todo = conflict.at(o);
                while (!todo.empty()) {
                    WireId w = todo.back();
                    todo.pop_back();
                    if (!branch.insert(w).second)
                        continue;
                    if (below.count(w))
                        for (WireId x : below.at(w))
                            todo.push_back(x);
                }
                for (auto &u : o->users) {
                    WireId uw = getCtx()->getNetinfoSinkWire(o, u);
                    if (uw != WireId() && branch.count(uw))
                        lost.emplace_back(o, u);
                }
                std::vector<WireId> order(branch.begin(), branch.end());
                std::sort(order.begin(), order.end(), [](const WireId &a, const WireId &b) {
                    return a.tile != b.tile ? a.tile < b.tile : a.index < b.index;
                });
                for (WireId w : order) {
                    saved.push_back({o, w, o->wires.at(w)});
                    unbindWire(w);
                }
            }
            std::vector<PipId> bound_const, bound_sig;
            for (PipId p : path) {
                bindPip(p, net, STRENGTH_STRONG);
                bound_const.push_back(p);
            }
            bool ok = true;
            for (auto &l : lost) {
                NetInfo *o = l.first;
                WireId uw = getCtx()->getNetinfoSinkWire(o, l.second);
                if (getBoundWireNet(uw) == o)
                    continue; // re-joined by an earlier sink's new branch
                if (!checkWireAvail(uw)) {
                    ok = false;
                    break;
                }
                std::priority_queue<QE> rq;
                std::unordered_map<WireId, std::pair<delay_t, PipId>> rb;
                WireId hit;
                rb[uw] = {0, PipId()};
                rq.push({0, seq++, uw});
                int rv = 0;
                while (!rq.empty() && rv++ < max_visit) {
                    QE e = rq.top();
                    rq.pop();
                    if (e.cost != rb.at(e.w).first)
                        continue;
                    if (e.w != uw && getBoundWireNet(e.w) == o) {
                        hit = e.w;
                        break;
                    }
                    for (auto uh : getPipsUphill(e.w)) {
                        if (!usable(uh) || !checkPipAvail(uh))
                            continue;
                        WireId s = getPipSrcWire(uh);
                        if (!checkWireAvail(s) && getBoundWireNet(s) != o)
                            continue;
                        delay_t c = e.cost + getPipDelay(uh).maxDelay() + 1;
                        auto it = rb.find(s);
                        if (it != rb.end() && it->second.first <= c)
                            continue;
                        rb[s] = {c, uh};
                        rq.push({c, seq++, s});
                    }
                }
                if (hit == WireId()) {
                    ok = false;
                    break;
                }
                for (WireId w = hit; rb.at(w).second != PipId();) {
                    PipId p = rb.at(w).second;
                    w = getPipDstWire(p);
                    bindPip(p, o, STRENGTH_WEAK);
                    bound_sig.push_back(p);
                }
            }
            if (!ok) {
                for (PipId p : bound_sig)
                    unbindWire(getPipDstWire(p));
                for (PipId p : bound_const)
                    if (getBoundPipNet(p) == net)
                        unbindWire(getPipDstWire(p));
                for (auto &s : saved) {
                    if (s.pm.pip != PipId())
                        bindPip(s.pm.pip, s.n, s.pm.strength);
                    else
                        bindWire(s.w, s.n, s.pm.strength);
                }
                ++n_failed;
                log_warning("%s sink %s.%s (bel %s): a constant path needs %d signal wire(s), and a disconnected "
                            "sink could not be re-routed; left unrouted, the pin reads its interconnect default on "
                            "the die\n",
                            cn.c_str(this), nameOf(usr.cell), usr.port.c_str(this), nameOfBel(usr.cell->bel),
                            int(saved.size()));
                continue;
            }
            ++n_ripped;
            std::string who;
            for (NetInfo *o : victims)
                who += std::string(who.empty() ? "" : ", ") + nameOf(o);
            log_info("    %s sink %s.%s (bel %s): %d hop(s) through %d signal wire(s); ripped %d wire(s) of [%s], "
                     "re-routed %d sink(s)\n",
                     cn.c_str(this), nameOf(usr.cell), usr.port.c_str(this), nameOfBel(usr.cell->bel),
                     int(path.size()), int(conflict_wires), int(saved.size()), who.c_str(),
                     int(lost.size()));
        }
    }
    log_info("Constant sinks routeVcc left unrouted: %d (%d where the FASM encodes the constant without a route: "
             "LUT input / FF SR=GND, CE=VCC / CARRY4 carry-in / F7F8 select=VCC / unregistered DSP CLK,CE,RST), %d "
             "routed through free wires, %d with rip-up, %d left unrouted\n",
             n_holdout, n_folded, n_free, n_ripped, n_failed);
    if (n_failed)
        log_error("%d constant sink(s) could not be routed (warnings above); a bitstream written now would hold "
                  "those pins at their interconnect default, not at the constant the netlist ties them to\n",
                  n_failed);
}

// BODGE: template a GT-clock -> BUFG route from the known-good Vivado path.
// The chipdb graph has no edge from the GT clock spine into the CLK_HROW
// CK_IN_R inputs, so no router can find this route; but the pips along
// Vivado's dedicated path all exist per-tile.  Bind them by name with
// STRENGTH_LOCKED (router2 then leaves the net alone) exactly as the golden
// ethsoc bitstream routes its three GT clocks on xc7vx485t quad 113:
//   CK_IN_R<k> (HROW of the GT region, Y26) -> CASCO<L> -> CASCIN/CASCO
//   cascade up Y78/Y130/Y182 -> CK_MUXED<L> -> BUFGCTRL<L/2>_I0 (tile Y204),
// with lane L in {2,6,12}.  The sink BUFGCTRL is moved to the lane's site.
// Hardcoded for xc7vx485t bottom-right; enable with NEXTPNR_GT_CLK_BODGE=1.
bool Arch::gtClockTemplateRoute(NetInfo *clk_net, PortRef &usr)
{
    if (!getenv("NEXTPNR_GT_CLK_BODGE"))
        return false;
    auto driver_type = clk_net->driver.cell ? clk_net->driver.cell->type : IdString();
    std::string dtype = driver_type.str(this);
    if (dtype.find("GTXE2") == std::string::npos && dtype.find("IBUFDS_GTE2") == std::string::npos)
        return false;
    if (usr.cell->type != id_BUFGCTRL)
        return false;

    static int next_slot = 0;
    static const int lanes[3] = {2, 6, 12};
    static const int ck_in[3] = {0, 1, 2};
    if (next_slot >= 3) {
        log_warning("GT clock bodge: out of template lanes for net %s\n", nameOf(clk_net));
        return false;
    }
    int L = lanes[next_slot], K = ck_in[next_slot];
    next_slot++;

    // Move the sink BUFGCTRL to the lane's dedicated site (BUFGCTRL_X0Y<L/2>)
    std::string target_site = "BUFGCTRL_X0Y" + std::to_string(L / 2);
    BelId target = getBelByName(id(target_site + "/BUFGCTRL"));
    if (target == BelId()) {
        log_warning("GT clock bodge: no bel %s/BUFGCTRL\n", target_site.c_str());
        return false;
    }
    if (usr.cell->bel != target) {
        CellInfo *evicted = getBoundBelCell(target);
        BelId old_bel = usr.cell->bel;
        if (old_bel != BelId())
            unbindBel(old_bel);
        if (evicted != nullptr) {
            unbindBel(target);
            if (old_bel != BelId())
                bindBel(old_bel, evicted, STRENGTH_STRONG);
        }
        bindBel(target, usr.cell, STRENGTH_STRONG);
        log_info("    GT clock bodge: moved %s to %s\n", nameOf(usr.cell), target_site.c_str());
    }

    // Bind the golden pip chain, resolving pips by tile + local wire names
    struct TPip { std::string tile, dst, src; };
    std::vector<TPip> pips;
    pips.push_back({"CLK_HROW_BOT_R_X192Y26",
                    "CLK_HROW_BOT_R_CK_BUFG_CASCO" + std::to_string(L),
                    "CLK_HROW_CK_IN_R" + std::to_string(K)});
    for (int y : {78, 130, 182})
        pips.push_back({"CLK_HROW_BOT_R_X192Y" + std::to_string(y),
                        "CLK_HROW_BOT_R_CK_BUFG_CASCO" + std::to_string(L),
                        "CLK_HROW_BOT_R_CK_BUFG_CASCIN" + std::to_string(L)});
    pips.push_back({"CLK_BUFG_BOT_R_X192Y204",
                    "CLK_BUFG_BUFGCTRL" + std::to_string(L / 2) + "_I0",
                    "CLK_BUFG_BOT_R_CK_MUXED" + std::to_string(L)});
    int bound = 0;
    setup_byname();
    for (auto &tp : pips) {
        auto tbn = tile_by_name.find(tp.tile);
        if (tbn == tile_by_name.end()) {
            log_warning("GT clock bodge: tile not found: %s\n", tp.tile.c_str());
            continue;
        }
        int tile = tbn->second;
        auto &td = chip_info->tile_types[chip_info->tile_insts[tile].type];
        PipId pip;
        for (int i = 0; i < td.num_pips; i++) {
            auto &pd = td.pip_data[i];
            if (pd.site != -1)
                continue;
            if (IdString(td.wire_data[pd.dst_index].name).str(this) == tp.dst &&
                IdString(td.wire_data[pd.src_index].name).str(this) == tp.src) {
                pip.tile = tile;
                pip.index = i;
                break;
            }
        }
        if (pip == PipId()) {
            log_warning("GT clock bodge: pip not found: %s/%s.%s\n", tp.tile.c_str(),
                        tp.dst.c_str(), tp.src.c_str());
            continue;
        }
        WireId src = getPipSrcWire(pip), dst = getPipDstWire(pip);
        if (getBoundWireNet(src) == nullptr)
            bindWire(src, clk_net, STRENGTH_LOCKED);
        if (getBoundWireNet(dst) == nullptr)
            bindWire(dst, clk_net, STRENGTH_LOCKED);
        bindPip(pip, clk_net, STRENGTH_LOCKED);
        bound++;
    }
    // Bind the (relocated) sink site wire so the general router sees the
    // arc as complete.
    WireId sink_wire = getCtx()->getNetinfoSinkWire(clk_net, usr);
    if (sink_wire != WireId() && getBoundWireNet(sink_wire) == nullptr)
        bindWire(sink_wire, clk_net, STRENGTH_LOCKED);
    log_info("    GT clock bodge: net %s lane %d via CK_IN_R%d (%d/%d pips bound)\n",
             nameOf(clk_net), L, K, bound, int(pips.size()));
    return bound > 0;
}

// Import a frozen routing region ("hard macro") from an external file and LOCK
// it, exactly as the GT clock bodge locks the clock spine (bindPip /
// STRENGTH_LOCKED, which router2 then leaves untouched).  This lets a
// hold-critical island (e.g. the 125 MHz eth PCS+MAC) carry a Vivado-generated,
// hold-clean place+route while nextpnr routes only the relaxed remainder and the
// async CDC boundary around it -- nextpnr itself does no hold analysis, so the
// frozen paths must come from a tool that does.
//
// File format: one pip per line
//     <net_name> <tile>/<src_wire_index>.<dst_wire_index>
// i.e. the owning net followed by a pip identified as tile + its src/dst wire
// indices -- the SAME canonical form getPipByName() parses, and covers BOTH
// fabric pips and site-internal pips (router2 routes site-internal arcs too, so
// a true freeze must lock them).  '#' begins a comment; blank lines ignored.
// The net name must match a net in the loaded design.  writeFixedRoutes() emits
// exactly this form.
void Arch::applyFixedRoutes(const std::string &filename)
{
    std::ifstream in(filename);
    if (!in)
        log_error("failed to open fixed-routes file '%s'\n", filename.c_str());
    setup_byname();
    log_info("Applying fixed routes from '%s'...\n", filename.c_str());

    auto trim = [](std::string s) -> std::string {
        size_t a = s.find_first_not_of(" \t\r\n");
        if (a == std::string::npos)
            return std::string();
        size_t b = s.find_last_not_of(" \t\r\n");
        return s.substr(a, b - a + 1);
    };

    int nbound = 0, nlines = 0, miss_net = 0, miss_tile = 0, miss_pip = 0, conflict = 0, malformed = 0;
    std::unordered_set<NetInfo *> fixed_nets;

    // hierarchy-seam-normalised net lookup: Vivado-extracted names join levels
    // with '/', yosys flatten with '.'; leaf names may contain literal '/' from
    // Vivado's own flattening.  Normalise both sides to '.' and fall back to
    // this map when the exact alias lookup misses.
    auto norm_name = [](std::string s) {
        for (auto &c : s)
            if (c == '/')
                c = '.';
        return s;
    };
    std::unordered_map<std::string, NetInfo *> norm_nets;
    for (auto &n : nets)
        norm_nets[norm_name(n.first.str(this))] = n.second.get();
    for (auto &a : net_aliases) {
        auto ni = nets.find(a.second);
        if (ni != nets.end())
            norm_nets[norm_name(a.first.str(this))] = ni->second.get();
    }
    // Two distinct Vivado nets can flatten to the same nextpnr base name; the
    // importer keeps one bare and prefixes '^' onto the other's leaf component
    // (e.g. inst.^pcspma_status = the SGMII_SPEED driver net vs inst.pcspma_status
    // = the TIMER net).  The Vivado-extracted routes carry each net's own true
    // name; the one that collided to the caret form is the DRIVEN internal net
    // whose golden pips must bind to IT, not to the bare collision partner.
    // Register the caret-stripped alias with precedence for caret nets that have
    // a real driver, so the routes lock the driven net's own tree.
    for (auto &n : nets) {
        std::string nm = norm_name(n.first.str(this));
        if (nm.find('^') == std::string::npos)
            continue;
        std::string stripped;
        for (char c : nm)
            if (c != '^')
                stripped += c;
        if (n.second->driver.cell != nullptr)
            norm_nets[stripped] = n.second.get(); // driven caret net wins the bare name
        else
            norm_nets.emplace(stripped, n.second.get());
    }

    // -------- topology-based net resolution (overrides name matching) --------
    // Vivado bus-bit reordering, scalar/register collisions and port-shadow
    // renames make a route's net NAME disagree with nextpnr's flattened net name
    // (e.g. routes 'addrb_dly[9]' whose signal nextpnr calls a different addrb_dly
    // bit -> golden pips lock to the WRONG net -> that net's real branch is left
    // unlocked and router2 can't complete it).  A route net's ROOT wire -- the one
    // src that never appears as a dst among its own pips -- is its driver's output
    // wire, which uniquely identifies the nextpnr net (drivers are unique).  Map
    // driver-wire -> net, group the routes by name, and for every group whose root
    // matches a placed driver, bind to THAT net regardless of the (renamed) name.
    // Map each net's driver to the WIRES the extracted routes actually start
    // from.  The routes skip the intra-slice output-mux site pips (no node), so a
    // net's ROOT wire is the slice OUTPUT (xMUX / *MUX / LOGIC_OUTS in the CLB
    // tile), NOT the raw driver belpin.  So key the belpin AND its same-tile
    // downstream output wires (a couple of intra-slice hops, staying out of INT).
    std::unordered_map<WireId, NetInfo *> drv_net;
    for (auto &n : nets) {
        NetInfo *ni = n.second.get();
        if (ni->driver.cell == nullptr || ni->driver.cell->bel == BelId())
            continue;
        WireId bp = getBelPinWire(ni->driver.cell->bel, ni->driver.port);
        if (bp == WireId())
            continue;
        int home = bp.tile;
        std::function<void(WireId, int)> rec = [&](WireId w, int depth) {
            WireId cw = canonicalWireId(chip_info, w.tile, w.index);
            // A wire reachable from TWO different drivers is a shared OUTMUX
            // (xMUX) output that several cells could drive -- mapping it to one
            // driver is a guess that binds the wrong net, so mark it ambiguous
            // (nullptr) and let it fall back to name matching.
            auto it = drv_net.find(cw);
            if (it == drv_net.end())
                drv_net[cw] = ni;
            else if (it->second != ni)
                it->second = nullptr;
            if (depth <= 0)
                return;
            for (auto pip : getPipsDownhill(cw)) { // pips attach to the canonical wire
                WireId d = getPipDstWire(pip);
                if (d.tile != home) // don't cross into shared INT routing
                    continue;
                rec(d, depth - 1);
            }
        };
        rec(bp, 3);
    }
    auto resolve_sd = [&](const std::string &ps, WireId &src, WireId &dst) -> bool {
        size_t arrow = ps.find("->");
        if (arrow != std::string::npos) {
            WireId s = getWireByName(id(trim(ps.substr(0, arrow))));
            WireId d = getWireByName(id(trim(ps.substr(arrow + 2))));
            if (s == WireId() || d == WireId())
                return false;
            src = canonicalWireId(chip_info, s.tile, s.index);
            dst = canonicalWireId(chip_info, d.tile, d.index);
            return true;
        }
        size_t slash = ps.find('/'), dot = ps.rfind('.');
        if (slash == std::string::npos || dot == std::string::npos || dot < slash)
            return false;
        auto tb = tile_by_name.find(ps.substr(0, slash));
        if (tb == tile_by_name.end())
            return false;
        int si, di;
        try {
            si = std::stoi(ps.substr(slash + 1, dot - slash - 1));
            di = std::stoi(ps.substr(dot + 1));
        } catch (...) {
            return false;
        }
        src = canonicalWireId(chip_info, tb->second, si);
        dst = canonicalWireId(chip_info, tb->second, di);
        return true;
    };
    std::unordered_map<std::string, std::vector<std::pair<WireId, WireId>>> byname;
    {
        std::string pl;
        while (std::getline(in, pl)) {
            auto h = pl.find('#');
            if (h != std::string::npos)
                pl = pl.substr(0, h);
            pl = trim(pl);
            if (pl.empty())
                continue;
            size_t sp2 = pl.find_first_of(" \t");
            if (sp2 == std::string::npos)
                continue;
            WireId s, d;
            if (resolve_sd(trim(pl.substr(sp2)), s, d))
                byname[pl.substr(0, sp2)].push_back({s, d});
        }
        in.clear();
        in.seekg(0);
    }
    std::unordered_map<std::string, NetInfo *> topo_net;
    int topo_hits = 0;
    for (auto &kv : byname) {
        std::unordered_set<WireId> dsts;
        for (auto &sd : kv.second)
            dsts.insert(sd.second);
        for (auto &sd : kv.second) {
            if (dsts.count(sd.first))
                continue; // has an upstream pip in this net -> not the root
            auto it = drv_net.find(sd.first);
            if (it != drv_net.end() && it->second != nullptr) {
                topo_net[kv.first] = it->second;
                topo_hits++;
                break;
            }
        }
    }
    log_info("    fixed-routes: %d/%zu route-nets resolved by driver topology\n", topo_hits, byname.size());

    std::string line;
    while (std::getline(in, line)) {
        auto hash = line.find('#');
        if (hash != std::string::npos)
            line = line.substr(0, hash);
        line = trim(line);
        if (line.empty())
            continue;
        nlines++;
        size_t sp = line.find_first_of(" \t");
        if (sp == std::string::npos) {
            if (malformed++ < 20)
                log_warning("fixed-routes: malformed line (no pip): '%s'\n", line.c_str());
            continue;
        }
        std::string netname = line.substr(0, sp);
        std::string pipspec = trim(line.substr(sp));

        NetInfo *net = nullptr;
        auto ov = topo_net.find(netname);
        if (ov != topo_net.end())
            net = ov->second; // driver-topology match wins over the (renamed) name
        if (net == nullptr)
            net = getNetByAlias(id(netname));
        if (net == nullptr) {
            auto nn = norm_nets.find(norm_name(netname));
            if (nn != norm_nets.end())
                net = nn->second;
        }
        if (net == nullptr) {
            if (miss_net++ < 20)
                log_warning("fixed-routes: net not found: '%s'\n", netname.c_str());
            continue;
        }

        // Two accepted pip forms:
        //  (a) index form  <tile>/<src_idx>.<dst_idx>   (nextpnr-native; writeFixedRoutes emits this)
        //  (b) wire-name   <src_wire>-><dst_wire>       (from Vivado/RapidWright extraction; wire names
        //                                                are shared Xilinx nomenclature, resolved by getWireByName)
        PipId pip;
        size_t arrow = pipspec.find("->");
        if (arrow != std::string::npos) {
            std::string srcname = trim(pipspec.substr(0, arrow));
            std::string dstname = trim(pipspec.substr(arrow + 2));
            WireId src = getWireByName(id(srcname));
            WireId dst = getWireByName(id(dstname));
            if (src == WireId() || dst == WireId()) {
                if (miss_tile++ < 20)
                    log_warning("fixed-routes: wire not found: '%s' or '%s'\n", srcname.c_str(), dstname.c_str());
                continue;
            }
            // Vivado-extracted names may be ANY member wire of a node (Vivado's
            // node root differs from ours); pips attach only to the canonical
            // node-root WireId, so canonicalise before the pip scan.
            src = canonicalWireId(chip_info, src.tile, src.index);
            dst = canonicalWireId(chip_info, dst.tile, dst.index);
            for (auto p : getPipsDownhill(src))
                if (getPipDstWire(p) == dst) {
                    pip = p;
                    break;
                }
            if (pip == PipId()) // fall back to an uphill scan (e.g. site-pin entry pips)
                for (auto p : getPipsUphill(dst))
                    if (getPipSrcWire(p) == src) {
                        pip = p;
                        break;
                    }
            if (pip == PipId()) {
                if (miss_pip++ < 20)
                    log_warning("fixed-routes: no pip %s->%s\n", srcname.c_str(), dstname.c_str());
                continue;
            }
        } else {
            size_t slash = pipspec.find('/');
            size_t dot = pipspec.rfind('.');
            if (slash == std::string::npos || dot == std::string::npos || dot < slash) {
                if (malformed++ < 20)
                    log_warning("fixed-routes: bad pip spec: '%s'\n", pipspec.c_str());
                continue;
            }
            std::string tilename = pipspec.substr(0, slash);
            int src_idx, dst_idx;
            try {
                src_idx = std::stoi(pipspec.substr(slash + 1, dot - slash - 1));
                dst_idx = std::stoi(pipspec.substr(dot + 1));
            } catch (...) {
                if (malformed++ < 20)
                    log_warning("fixed-routes: non-numeric wire index: '%s'\n", pipspec.c_str());
                continue;
            }
            auto tbn = tile_by_name.find(tilename);
            if (tbn == tile_by_name.end()) {
                if (miss_tile++ < 20)
                    log_warning("fixed-routes: tile not found: '%s'\n", tilename.c_str());
                continue;
            }
            int tile = tbn->second;
            auto &td = chip_info->tile_types[chip_info->tile_insts[tile].type];
            for (int i = 0; i < td.num_pips; i++) {
                if (td.pip_data[i].src_index == src_idx && td.pip_data[i].dst_index == dst_idx) {
                    pip.tile = tile;
                    pip.index = i;
                    break;
                }
            }
            if (pip == PipId()) {
                if (miss_pip++ < 20)
                    log_warning("fixed-routes: no pip %s/%d.%d\n", tilename.c_str(), src_idx, dst_idx);
                continue;
            }
        }
        // Already claimed (e.g. by the clock spine or a duplicate line)?  Skip
        // rather than trip the bindPip assert; warn only on a real conflict.
        NetInfo *pn = getBoundPipNet(pip);
        if (pn != nullptr) {
            if (pn != net && conflict++ < 20)
                log_warning("fixed-routes: pip %s already bound to '%s', wanted '%s'\n",
                            getPipName(pip).str(this).c_str(), nameOf(pn), nameOf(net));
            continue;
        }
        WireId src = getPipSrcWire(pip), dst = getPipDstWire(pip);
        NetInfo *sn = getBoundWireNet(src), *dn = getBoundWireNet(dst);
        // A wire already owned by a DIFFERENT net means the file mis-associates
        // pips (e.g. a lossy net-name mapping).  Skip with a warning rather than
        // trip bindPip's wire-ownership assert.
        if ((sn != nullptr && sn != net) || (dn != nullptr && dn != net)) {
            if (conflict++ < 20)
                log_warning("fixed-routes: pip %s wire owned by another net (%s); skipping\n",
                            getPipName(pip).str(this).c_str(), nameOf(sn != nullptr && sn != net ? sn : dn));
            continue;
        }
        if (sn == nullptr)
            bindWire(src, net, STRENGTH_LOCKED);
        if (dn == nullptr)
            bindWire(dst, net, STRENGTH_LOCKED);
        bindPip(pip, net, STRENGTH_LOCKED);
        fixed_nets.insert(net);
        nbound++;
    }
    log_info("    fixed-routes: bound %d/%d pips (net-miss %d, tile-miss %d, pip-miss %d, conflict %d, malformed %d)\n",
             nbound, nlines, miss_net, miss_tile, miss_pip, conflict, malformed);

    // LUT-pin TEMPLATE: align every frozen LUT's input ports to the physical
    // input sitewire each net's locked (inter-slice) route actually delivers it
    // to.  A6<->D6 is 1:1, and although A1..A5 permute among D1..D5 via the input
    // crossbar, with FIXED routes each net is pinned to ONE Dx sitewire -- so the
    // port carrying it must sit on the matching belpin or its arc targets the
    // wrong sitewire and the router cannot complete the last mile through the
    // reserved macro.  This is the structural fixup that lets the router route
    // the frozen block natively (no hooking): recognise the LUT, take its pin
    // assignment from the routing template.  Swapping ports drags X_ORIG_PORT
    // (drives the FASM INIT permutation) so the LUT function is preserved.
    //
    // Greedy per-target swaps converge (desired belpin per net is a bijection).
    // Fractured 5LUT+6LUT share the A1..A5 sitewires AND the same input nets, so
    // aligning each cell independently to the shared per-sitewire net stays
    // consistent.  Only fixed (locked-route-fed) LUTs are touched: a fresh LUT's
    // inputs carry no fixed net, so dnet stays null and it is skipped.
    int pin_swaps = 0;
    for (auto &cellp : cells) {
        CellInfo *ci = cellp.second.get();
        if (ci->type != id("SLICE_LUTX") || ci->bel == BelId())
            continue;
        int zpos = getBelLocation(ci->bel).z & 0xF;
        if (zpos != BEL_6LUT && zpos != BEL_5LUT)
            continue;
        int npin = (zpos == BEL_6LUT) ? 6 : 5;
        // Align all inputs: nextpnr's router treats each belpin as fixed to its
        // tile input (A6-only leaves A1..A5 mismatched -> hooking collides ->
        // 516-overused livelock), so the swap IS needed for routing.  KNOWN BUG:
        // for ~15 frozen LUTs the A1..A5 swap+INIT-permutation writes a WRONG
        // function (popcount changes) -- the detected pin disagrees with golden's
        // INIT.  TODO: reconcile the direct-input detection with the golden INIT
        // (or emit golden's INIT for stamped cells) so these stop corrupting.
        for (int t = 1; t <= npin; t++) {
            IdString tgt = id("A" + std::to_string(t));
            WireId sw = getBelPinWire(ci->bel, tgt);
            if (sw == WireId())
                continue;
            // The locked route binds to the CANONICAL node-root wire, which for a
            // LUT input differs from the raw belpin site wire -- so canonicalise
            // before probing.  The belpin's uphill is an intra-slice crossbar: it
            // can be fed from ANY of the tile input wires (D1..D5), so a naive scan
            // returns whichever is bound first -- the WRONG net.  The net golden
            // routes to THIS pin arrives on the DIRECT tile input wire whose name
            // ends in the same pin id (belpin "D5" <- "..._D5"); match only that.
            WireId csw = canonicalWireId(chip_info, sw.tile, sw.index);
            std::string swn = nameOfWire(sw);
            std::string pin = swn.substr(swn.rfind('/') + 1); // e.g. "D5"
            std::string want = "_" + pin;
            NetInfo *dnet = getBoundWireNet(csw);
            if (dnet != nullptr && !fixed_nets.count(dnet))
                dnet = nullptr;
            if (dnet == nullptr) {
                for (auto pip : getPipsUphill(csw)) {
                    WireId s = getPipSrcWire(pip);
                    std::string sn = nameOfWire(s);
                    std::string stail = sn.substr(sn.rfind('/') + 1);
                    if (stail.size() < want.size() ||
                        stail.compare(stail.size() - want.size(), want.size(), want) != 0)
                        continue; // not the direct tile input for this belpin
                    NetInfo *bn = getBoundWireNet(canonicalWireId(chip_info, s.tile, s.index));
                    if (bn != nullptr && fixed_nets.count(bn)) {
                        dnet = bn;
                        break;
                    }
                }
            }
            if (dnet == nullptr)
                continue;
            NetInfo *tnet = (ci->ports.count(tgt) && ci->ports.at(tgt).net) ? ci->ports.at(tgt).net : nullptr;
            if (tnet == dnet)
                continue; // already on the right belpin
            // find the port currently carrying dnet
            IdString src_pin = IdString();
            for (int k = 1; k <= npin; k++) {
                IdString pin = id("A" + std::to_string(k));
                if (ci->ports.count(pin) && ci->ports.at(pin).net == dnet) {
                    src_pin = pin;
                    break;
                }
            }
            if (src_pin == IdString())
                continue; // this cell doesn't use dnet
            // swap src_pin <-> tgt (nets + X_ORIG_PORT attrs)
            IdString oa_src = id("X_ORIG_PORT_" + src_pin.str(this)),
                     oa_tgt = id("X_ORIG_PORT_" + tgt.str(this));
            std::string orig_src = ci->attrs.count(oa_src) ? ci->attrs.at(oa_src).as_string() : std::string();
            std::string orig_tgt = ci->attrs.count(oa_tgt) ? ci->attrs.at(oa_tgt).as_string() : std::string();
            disconnect_port(getCtx(), ci, src_pin);
            if (tnet != nullptr)
                disconnect_port(getCtx(), ci, tgt);
            if (!ci->ports.count(tgt)) {
                ci->ports[tgt].name = tgt;
                ci->ports[tgt].type = PORT_IN;
            }
            connect_port(getCtx(), dnet, ci, tgt);
            if (tnet != nullptr)
                connect_port(getCtx(), tnet, ci, src_pin);
            ci->attrs.erase(oa_src);
            ci->attrs.erase(oa_tgt);
            if (!orig_src.empty())
                ci->attrs[oa_tgt] = orig_src;
            if (!orig_tgt.empty())
                ci->attrs[oa_src] = orig_tgt;
            pin_swaps++;
        }
    }
    log_info("    fixed-routes: %d LUT-pin template swaps\n", pin_swaps);

    // Complete the last mile of every locked arc.  With the hard-macro
    // contract (router2 now RESERVES locked wires to their own net rather
    // than marking them globally unavailable), router2 completes each macro
    // net's site-pin last-mile itself with a real maze route -- so the old
    // external BFS "hook" (which GUESSED wires and failed ~386 arcs on the
    // golden macro) is disabled by default.  Set NEXTPNR_FIXEDROUTES_HOOK=1
    // to re-enable the legacy hooking for comparison.
    if (getenv("NEXTPNR_FIXEDROUTES_HOOK") == nullptr) {
        log_info("    fixed-routes: last-mile left to router2 (reserved-net contract)\n");
        return;
    }
    int hooked = 0, hook_fail = 0;
    for (NetInfo *net : fixed_nets) {
        // source: walk DOWNHILL from the driver wire until we meet the tree
        WireId src_wire = getCtx()->getNetinfoSourceWire(net);
        auto hook = [&](WireId start, bool downhill) -> bool {
            if (start == WireId())
                return true;
            if (getBoundWireNet(start) == net)
                return true;
            std::queue<WireId> visit;
            std::unordered_map<WireId, PipId> backtrace;
            visit.push(start);
            int iter = 0;
            WireId found = WireId();
            while (!visit.empty() && iter++ < 5000) {
                WireId cur = visit.front();
                visit.pop();
                if (getBoundWireNet(cur) == net) {
                    found = cur;
                    break;
                }
                if (downhill) {
                    for (auto p : getPipsDownhill(cur)) {
                        if (!checkPipAvail(p))
                            continue;
                        WireId next = getPipDstWire(p);
                        NetInfo *bn = getBoundWireNet(next);
                        if (bn != nullptr && bn != net)
                            continue;
                        if (backtrace.count(next))
                            continue;
                        backtrace[next] = p;
                        visit.push(next);
                    }
                } else {
                    for (auto p : getPipsUphill(cur)) {
                        if (!checkPipAvail(p))
                            continue;
                        WireId next = getPipSrcWire(p);
                        NetInfo *bn = getBoundWireNet(next);
                        if (bn != nullptr && bn != net)
                            continue;
                        if (backtrace.count(next))
                            continue;
                        backtrace[next] = p;
                        visit.push(next);
                    }
                }
            }
            if (found == WireId())
                return false;
            // walk back from found to start; verify ownership first (a
            // conflicting wire means an unresolved physical-pin clash)
            WireId cur = found;
            while (cur != start) {
                PipId p = backtrace.at(cur);
                WireId prev = downhill ? getPipSrcWire(p) : getPipDstWire(p);
                NetInfo *pn = getBoundWireNet(prev);
                if (pn != nullptr && pn != net)
                    return false;
                cur = prev;
            }
            cur = found;
            while (cur != start) {
                PipId p = backtrace.at(cur);
                WireId prev = downhill ? getPipSrcWire(p) : getPipDstWire(p);
                // the pip's DST wire: never rebind a wire that already has a
                // driver pip in this net -- overwriting it orphans the
                // original subtree and can create a pip cycle (router2's
                // arc-reconstruction walk then spins forever)
                WireId dstw = downhill ? getPipDstWire(p) : getPipDstWire(p);
                bool dst_driven = false;
                {
                    NetInfo *dn = getBoundWireNet(dstw);
                    if (dn == net && net->wires.count(dstw) && net->wires.at(dstw).pip != PipId())
                        dst_driven = true;
                }
                if (getBoundWireNet(cur) == nullptr)
                    bindWire(cur, net, STRENGTH_LOCKED);
                if (getBoundWireNet(prev) == nullptr)
                    bindWire(prev, net, STRENGTH_LOCKED);
                if (!dst_driven && getBoundPipNet(p) == nullptr)
                    bindPip(p, net, STRENGTH_LOCKED);
                cur = prev;
            }
            return true;
        };
        if (!hook(src_wire, true)) {
            if (hook_fail++ < 10)
                log_warning("fixed-routes: could not hook source of '%s' onto locked tree\n", nameOf(net));
        } else
            hooked++;
        for (auto &usr : net->users) {
            WireId sink = getCtx()->getNetinfoSinkWire(net, usr);
            if (!hook(sink, false)) {
                if (hook_fail++ < 10) {
                    log_warning("fixed-routes: could not hook sink %s.%s of '%s' onto locked tree\n",
                                usr.cell->name.c_str(this), usr.port.c_str(this), nameOf(net));
                    log_warning("    sink wire %s; first-hop uphill:\n", getWireName(sink).c_str(this));
                    for (auto p1 : getPipsUphill(sink)) {
                        WireId w1 = getPipSrcWire(p1);
                        NetInfo *b1 = getBoundWireNet(w1);
                        log_warning("      %s avail=%d net=%s\n", getWireName(w1).c_str(this),
                                    int(checkPipAvail(p1)), b1 ? nameOf(b1) : "-");
                    }
                }
            } else
                hooked++;
        }
    }
    log_info("    fixed-routes: hooked %d arc endpoints onto locked trees (%d failures)\n", hooked, hook_fail);

    // Break pip cycles: node canonicalisation can fold two distinct Vivado
    // pips (e.g. a bidirectional pair) into a 2-wire loop, and router2's
    // setup walks pip chains with no cycle guard (spins forever).  Walk every
    // bound wire's driver chain; any wire revisited within one walk closes a
    // cycle -- unbind the pip that closes it (the orphaned fragment then
    // terminates at an unbound wire, which router2 handles).
    int cycles_broken = 0;
    for (NetInfo *net : fixed_nets) {
        std::vector<PipId> to_unbind;
        std::unordered_set<WireId> checked;
        for (auto &wv : net->wires) {
            WireId start = wv.first;
            if (checked.count(start))
                continue;
            std::unordered_set<WireId> path;
            WireId cursor = start;
            int steps = 0;
            while (steps++ < 100000) {
                if (path.count(cursor)) {
                    to_unbind.push_back(net->wires.at(cursor).pip);
                    cycles_broken++;
                    break;
                }
                path.insert(cursor);
                auto it = net->wires.find(cursor);
                if (it == net->wires.end() || it->second.pip == PipId())
                    break; // reached root or unbound wire: terminates
                cursor = getPipSrcWire(it->second.pip);
            }
            for (auto w : path)
                checked.insert(w);
        }
        for (auto p : to_unbind)
            if (getBoundPipNet(p) != nullptr)
                unbindPip(p);
    }
    if (cycles_broken > 0)
        log_warning("fixed-routes: broke %d pip cycles created by node canonicalisation\n", cycles_broken);
}

// Dump the current routing in the applyFixedRoutes() file format
// (<net> <tile>/<src_idx>.<dst_idx>).  Emits EVERY bound pip, fabric and
// site-internal alike, so that read-back fully freezes the design (router2
// routes site-internal arcs, so those must be locked too).  Round-tripping a
// full routed design through write->read must re-bind every pip and leave the
// router with nothing to do (self-test); a filtered subset captures a hard
// macro's frozen island.
void Arch::writeFixedRoutes(const std::string &filename) const
{
    std::ofstream out(filename);
    if (!out)
        log_error("failed to open fixed-routes output '%s'\n", filename.c_str());
    out << "# nextpnr-xilinx fixed-routes: <net> <tile>/<src_idx>.<dst_idx>\n";
    int npips = 0, nnets = 0;
    for (auto &np : nets) {
        NetInfo *ni = np.second.get();
        bool any = false;
        for (auto &w : ni->wires) {
            PipId pip = w.second.pip;
            if (pip == PipId())
                continue;
            auto &pd = locInfo(pip).pip_data[pip.index];
            out << ni->name.str(this) << ' ' << chip_info->tile_insts[pip.tile].name.get() << '/' << pd.src_index
                << '.' << pd.dst_index << '\n';
            npips++;
            any = true;
        }
        if (any)
            nnets++;
    }
    log_info("Wrote %d fixed-route pips across %d nets to '%s'\n", npips, nnets, filename.c_str());
}

void Arch::routeClock()
{
    log_info("Routing global clocks...\n");
    // Clock nets whose golden distribution is captured in the fixed-routes file
    // (the frozen hard-macro's 125MHz eth clock: txoutclk / bufg_userclk / ...)
    // must NOT be (re)built here -- routeClock picks its own, unvalidated GCLK
    // lanes (GCLKxx) that don't propagate on silicon.  Leave them for
    // applyFixedRoutes to bind EXACTLY as golden (validated GCLK16/17 spine).
    auto clknorm = [](const std::string &s) {
        std::string r;
        for (char c : s)
            if (c != '^')
                r += (c == '/' ? '.' : c);
        return r;
    };
    std::unordered_set<std::string> fixed_clocks;
    {
        std::string fn = str_or_default(settings, id("fixed-routes"), "");
        if (!fn.empty()) {
            std::ifstream fin(fn);
            std::string ln;
            while (std::getline(fin, ln)) {
                auto h = ln.find('#');
                if (h != std::string::npos)
                    ln = ln.substr(0, h);
                size_t b = ln.find_first_not_of(" \t\r\n");
                if (b == std::string::npos)
                    continue;
                size_t sp = ln.find_first_of(" \t", b);
                if (sp == std::string::npos)
                    continue;
                fixed_clocks.insert(clknorm(ln.substr(b, sp - b)));
            }
        }
    }
    // Special pass for faster routing of global clock psuedo-net
    for (auto net : sorted(nets)) {
        NetInfo *clk_net = net.second;
        auto clk_driver = clk_net->driver;
        if (clk_driver.cell == nullptr)
            continue;
        auto driver_type = clk_driver.cell->type;
        auto no_users = clk_net->users.size();
        auto clk_net_user = no_users == 1 ? clk_net->users.front().cell : nullptr;
        auto clk_net_user_type = clk_net_user == nullptr ? IdString() : clk_net_user->type;
        auto from_pll_or_mmcm =
            driver_type == id_PLLE2_ADV_PLLE2_ADV ||
            driver_type == id_MMCME2_ADV_MMCME2_ADV;
        auto to_pll_or_mmcm =
            clk_net_user_type == id_PLLE2_ADV_PLLE2_ADV ||
            clk_net_user_type == id_MMCME2_ADV_MMCME2_ADV;
        auto to_pll_mmcm_clkin1 = to_pll_or_mmcm && clk_net->users.front().port == id_CLKIN1;

        // A single-user net feeding a BUFGCTRL clock input (I0) — e.g. the
        // IBUFDS->BUFG input net — must reach the buffer through the dedicated
        // CCIO->HCLK_CMT->CLK_HROW->CK_MUXED backbone.  Left to the general
        // router it grabs the fabric pip CLK_BUFG_..._IMUX*_*->BUFGCTRL_I0,
        // which does NOT deliver a working clock (the BUFG output is dead and
        // the whole design freezes).  Route it here as a global so the
        // dedicated path is bound LOCKED before the general router runs.
        auto to_bufg_input = (no_users == 1 && clk_net_user_type == id_BUFGCTRL &&
                              clk_net->users.front().port == id_I0);

        // check if we have a global clock net, skip otherwise
        bool is_global = false;
        if ((driver_type == id_BUFGCTRL    || driver_type == id_BUFCE_BUFG_PS ||
             driver_type == id_BUFCE_BUFCE || driver_type == id_BUFGCE_DIV_BUFGCE_DIV) &&
            clk_driver.port == id_O)
            is_global = true;
        else if (no_users == 1 && from_pll_or_mmcm &&
                 (clk_net_user_type == id_BUFGCTRL || clk_net_user_type == id_BUFCE_BUFCE ||
                  clk_net_user_type == id_BUFGCE_DIV_BUFGCE_DIV))
            is_global = true;
        else if (to_pll_mmcm_clkin1)
            is_global = true;
        else if (to_bufg_input)
            is_global = true;
        if (!is_global)
            continue;

        if (fixed_clocks.count(clknorm(clk_net->name.str(this)))) {
            log_info("    clock '%s' left to fixed-routes (golden distribution)\n", clk_net->name.c_str(this));
            continue;
        }

        log_info("    routing clock '%s'\n", clk_net->name.c_str(this));
        WireId clk_src = getCtx()->getNetinfoSourceWire(clk_net);
        if (clk_src == WireId()) {
            log_warning("    clock '%s': driver has no source wire (imported macro?), skipping\n",
                        clk_net->name.c_str(this));
            continue;
        }
        if (getBoundWireNet(clk_src) == nullptr)
            bindWire(clk_src, clk_net, STRENGTH_LOCKED);

        for (auto &usr : clk_net->users) {
            std::queue<WireId> visit;
            std::unordered_map<WireId, PipId> backtrace;
            WireId dest = WireId();

            auto sink_wire = getCtx()->getNetinfoSinkWire(clk_net, usr);
            if (sink_wire == WireId()) {
                log_warning("        clock '%s' user %s.%s has no sink wire, skipping arc\n",
                            clk_net->name.c_str(this), usr.cell->name.c_str(this), usr.port.c_str(this));
                continue;
            }
            if (getBoundWireNet(sink_wire) == clk_net)
                continue; // already routed by fixed-routes
            if (getCtx()->debug) {
                auto sink_wire_name = "(uninitialized)";
                if (sink_wire != WireId())
                    sink_wire_name = nameOfWire(sink_wire);
                log_info("        routing arc to %s.%s (wire %s):\n", usr.cell->name.c_str(this), usr.port.c_str(this), sink_wire_name);
            }

            visit.push(sink_wire);
            while (!visit.empty()) {
                WireId curr = visit.front();
                visit.pop();
                if (getBoundWireNet(curr) == clk_net) {
                    dest = curr;
                    break;
                }
                for (auto uh : getPipsUphill(curr)) {
                    if (!checkPipAvail(uh)) {
                        if (getCtx()->debug) log_info("            skipping unavailable pip %s\n", getPipName(uh).c_str(this));
                        continue;
                    }
                    WireId src = getPipSrcWire(uh);
                    auto srcname = getWireName(src).str(this);
                    if (backtrace.count(src)) {
                        continue;
                    }
                    int intent = wireIntent(src);
                    if (intent == ID_NODE_DOUBLE || intent == ID_NODE_HLONG || intent == ID_NODE_HQUAD ||
                        intent == ID_NODE_VLONG || intent == ID_NODE_VQUAD || intent == ID_NODE_SINGLE ||
                        intent == ID_NODE_CLE_OUTPUT || intent == ID_NODE_OPTDELAY || intent == ID_BENTQUAD ||
                        intent == ID_DOUBLE || intent == ID_HLONG || intent == ID_HQUAD || intent == ID_OPTDELAY ||
                        intent == ID_SINGLE || intent == ID_VLONG || intent == ID_VLONG12 || intent == ID_VQUAD ||
                        intent == ID_PINBOUNCE)
                        {
                            continue;
                        }
                    auto avail     = checkWireAvail(src);
                    auto bound_net = getBoundWireNet(src);
                    if (!avail && bound_net != clk_net)
                        {
                            if (getCtx()->debug)
                                log_info("            skipping unavailable wire %s used by net %s\n", srcname.c_str(), bound_net->name.c_str(this));
                            continue;
                        }
                    backtrace[src] = uh;
                    visit.push(src);
                }
            }
            if (dest == WireId()) {
                log_info("            failed to find a route using dedicated resources.\n");
                if (to_pll_mmcm_clkin1 || to_bufg_input) {
                    // Due to some missing pips, currently special case more lenient solution
                    std::queue<WireId> empty;
                    std::swap(visit, empty);
                    backtrace.clear();
                    visit.push(sink_wire);
                    while (!visit.empty()) {
                        WireId curr = visit.front();
                        visit.pop();
                        if (getBoundWireNet(curr) == clk_net) {
                            dest = curr;
                            break;
                        }
                        for (auto uh : getPipsUphill(curr)) {
                            if (!checkPipAvail(uh))
                                continue;
                            WireId src = getPipSrcWire(uh);
                            if (backtrace.count(src))
                                continue;
                            if (!checkWireAvail(src) && getBoundWireNet(src) != clk_net)
                                continue;
                            backtrace[src] = uh;
                            visit.push(src);
                        }
                    }
                    if (dest == WireId()) {
                        if (gtClockTemplateRoute(clk_net, usr))
                            continue;
                        continue;
                    }
                } else {
                    continue;
                }
            }
            while (backtrace.count(dest)) {
                auto uh = backtrace[dest];
                dest = getPipDstWire(uh);
                if (getCtx()->debug)
                    log_info("            bind pip %s\n", nameOfPip(uh));
                bindWire(dest, clk_net, STRENGTH_LOCKED);
                bindPip(uh, clk_net, STRENGTH_LOCKED);
            }
        }
    }
#if 0
    for (auto net : sorted(nets)) {
        NetInfo *ni = net.second;
        for (auto &usr : ni->users) {
            if (usr.cell->type != id_BUFGCTRL || usr.port != id("I0"))
                continue;
            WireId dst = getCtx()->getNetinfoSinkWire(ni, usr);
            std::queue<WireId> visit;
            visit.push(dst);
            int i = 0;
            while(!visit.empty() && i < 5000) {
                WireId curr = visit.front();
                visit.pop();
                log("  %s\n", nameOfWire(curr));
                for (auto pip : getPipsUphill(curr)) {
                    auto &pd = locInfo(pip).pip_data[pip.index];
                    log_info("    p %s sr %s (t %d s %d sv %d)\n", nameOfPip(pip), nameOfWire(getPipSrcWire(pip)), pd.flags, pd.site, pd.site_variant);
                    if (!checkPipAvail(pip)) {
                        log("      p unavail\n");
                        continue;
                    }
                    WireId src = getPipSrcWire(pip);
                    if (!checkWireAvail(src)) {
                        log("      w unavail (%s)\n", nameOf(getBoundWireNet(src)));
                        continue;
                    }
                    log_info("     p %s s %s\n", nameOfPip(pip), nameOfWire(src));
                    visit.push(src);
                }
                ++i;
            }
        }
    }
#endif
}

void Arch::findSourceSinkLocations()
{
    // Use a backwards BFS to find the real location of sinks, on a best-effort basis
#if 1
    for (auto net : sorted(nets)) {
        NetInfo *ni = net.second;
        for (auto &usr : ni->users) {
            BelId bel = usr.cell->bel;
            if (bel == BelId() || isLogicTile(bel) || (xc7 && isBRAMTile(bel)))
                continue; // don't need to do this for logic bels, which are always next to their INT
            WireId sink = getCtx()->getNetinfoSinkWire(ni, usr);
            if (sink == WireId() || sink_locs.count(sink))
                continue;
            std::queue<WireId> visit;
            std::unordered_map<WireId, WireId> backtrace;
            int iter = 0;
            // as this is a best-effort optimisation to slightly improve routing,
            // don't spend too long with a nice low iteration limit
            const int iter_max = 500;
            visit.push(sink);
            while (!visit.empty() && iter < iter_max) {
                ++iter;
                WireId cursor = visit.front();
                visit.pop();
                if (wireInfo(cursor).site == -1) {
                    int intent = wireIntent(cursor);
                    if (intent != ID_NODE_PINFEED && intent != ID_PSEUDO_VCC && intent != ID_PSEUDO_GND &&
                        intent != ID_INTENT_DEFAULT && intent != ID_NODE_DEDICATED && intent != ID_NODE_OPTDELAY &&
                        intent != ID_PINFEED && intent != ID_INPUT) {
                        int tile = cursor.tile == -1 ? chip_info->nodes[cursor.index].tile_wires[0].tile : cursor.tile;
                        sink_locs[sink] = Loc(tile % chip_info->width, tile / chip_info->width, 0);
                        if (getCtx()->debug) {
                            log_info("%s <---- %s\n", nameOfWire(sink), nameOfWire(cursor));
                        }

                        while (backtrace.count(cursor)) {
                            cursor = backtrace.at(cursor);
                            if (!sink_locs.count(cursor)) {
                                sink_locs[cursor] = Loc(tile % chip_info->width, tile / chip_info->width, 0);
                            }
                        }

                        break;
                    }
                }
                for (auto pip : getPipsUphill(cursor)) {
                    WireId src = getPipSrcWire(pip);
                    if (!backtrace.count(src)) {
                        backtrace[src] = cursor;
                        visit.push(getPipSrcWire(pip));
                    }
                }
            }
        }

        auto &drv = ni->driver;
        if (drv.cell != nullptr) {
            BelId bel = drv.cell->bel;
            if (bel == BelId() || isLogicTile(bel))
                continue; // don't need to do this for logic bels, which are always next to their INT
            WireId source = getCtx()->getNetinfoSourceWire(ni);
            if (source == WireId() || source_locs.count(source))
                continue;
            std::queue<WireId> visit;
            std::unordered_map<WireId, WireId> backtrace;
            int iter = 0;
            // as this is a best-effort optimisation to slightly improve routing,
            // don't spend too long with a nice low iteration limit
            const int iter_max = 500;
            visit.push(source);
            while (!visit.empty() && iter < iter_max) {
                ++iter;
                WireId cursor = visit.front();
                visit.pop();
                if (wireInfo(cursor).site == -1) {
                    int intent = wireIntent(cursor);
                    if (intent != ID_NODE_PINFEED && intent != ID_PSEUDO_VCC && intent != ID_PSEUDO_GND &&
                        intent != ID_INTENT_DEFAULT && intent != ID_NODE_DEDICATED && intent != ID_NODE_OPTDELAY &&
                        intent != ID_NODE_OUTPUT && intent != ID_NODE_INT_INTERFACE) {
                        int tile = cursor.tile == -1 ? chip_info->nodes[cursor.index].tile_wires[0].tile : cursor.tile;
                        source_locs[source] = Loc(tile % chip_info->width, tile / chip_info->width, 0);
                        if (getCtx()->debug) {
                            log_info("%s ----> %s\n", nameOfWire(source), nameOfWire(cursor));
                        }

                        while (backtrace.count(cursor)) {
                            cursor = backtrace.at(cursor);
                            if (!source_locs.count(cursor)) {
                                source_locs[cursor] = Loc(tile % chip_info->width, tile / chip_info->width, 0);
                            }
                        }

                        break;
                    }
                }
                for (auto pip : getPipsDownhill(cursor)) {
                    WireId dst = getPipDstWire(pip);
                    if (!backtrace.count(dst)) {
                        backtrace[dst] = cursor;
                        visit.push(getPipDstWire(pip));
                    }
                }
            }
        }
    }
#endif
}

void Arch::setupLutPinWires()
{
    // NEXTPNR_LUT_PIN_DELAY: the source wire of every LUT permutation pip is the site wire of a physical input pin,
    // and the pip's extra_data names it: (eight << 8) | (physical pin << 4) | logical pin
    lut_pin_wire.assign(chip_info->num_tiletypes, {});
    int n = 0, n_a6perm = 0;
    for (int t = 0; t < chip_info->num_tiletypes; t++) {
        auto &tt = chip_info->tile_types[t];
        for (int i = 0; i < tt.num_pips; i++) {
            auto &pd = tt.pip_data[i];
            if (pd.flags != PIP_LUT_PERMUTATION)
                continue;
            int from = (pd.extra_data >> 4) & 0xF;
            if (from > 5)
                continue;
            if (from == 5 && (pd.extra_data & 0xF) != 5)
                ++n_a6perm;
            auto &tbl = lut_pin_wire[t];
            if (int(tbl.size()) < tt.num_wires)
                tbl.resize(tt.num_wires, -1);
            if (tbl[pd.src_index] < 0)
                ++n;
            tbl[pd.src_index] = int8_t(from);
        }
    }
    // a pin wire that is part of a node in some tile instance is addressed by its node there
    int nn = 0;
    for (int ti = 0; ti < chip_info->num_tiles; ti++) {
        auto &tin = chip_info->tile_insts[ti];
        auto &tbl = lut_pin_wire[tin.type];
        for (int w = 0; w < int(tbl.size()) && w < tin.num_tile_wires; w++) {
            if (tbl[w] < 0 || tin.tile_wire_to_node[w] < 0)
                continue;
            if (lut_pin_node.empty())
                lut_pin_node.assign(chip_info->num_nodes, -1);
            lut_pin_node[tin.tile_wire_to_node[w]] = tbl[w];
            ++nn;
        }
    }
    log_info("LUT pin delays: %d LUT input pin wires (per tile type) and %d nodal ones carry their pin's site-pin "
             "delay (A1 516 .. A6 5 ps); physical A6 closed to used 5LUT sites (NEXTPNR_LUT_PIN_DELAY); %d permutation pips "
             "from A6 to another pin (per tile type)\n", n, nn, n_a6perm);
}

// asyncfpga3 npnr: NEXTPNR_LUT_A6=1 (default off).  The chipdb has no LUT permutation pip from physical A6, so the
// router can only give an input A6 if the netlist already has it there (logical I5).  A6's site-pin delay is ~5 ps
// against 112-516 ps for A1..A5 (see lutPinDelayOn), so before routing, every LUT alone in its LUT6 slot (no 5LUT beside
// it: a fractured LUT6_2 needs A6 = 1; not a memory or SRL) gets its most critical input on A6: moved there when A6 is
// free, swapped with what is there when that is less critical.  X_ORIG_PORT moves with the net, so the FASM's INIT is
// the same logical function (fasm.cc evaluates the INIT through it).  Criticality: get_criticalities(), i.e. the
// cycle-time criticality when NEXTPNR_ASYNC_GRAPH is set; an input below NEXTPNR_LUT_A6_MIN (default 0.05) stays.
void Arch::assignCriticalA6()
{
    const char *e = getenv("NEXTPNR_LUT_A6");
    if (e == nullptr || atoi(e) == 0)
        return;
    const char *em = getenv("NEXTPNR_LUT_A6_MIN");
    float min_crit = em ? float(atof(em)) : 0.05f;
    NetCriticalityMap crit;
    get_criticalities(getCtx(), &crit);
    auto crit_of = [&](CellInfo *ci, IdString port) -> float {
        auto fnd = ci->ports.find(port);
        if (fnd == ci->ports.end() || fnd->second.net == nullptr)
            return -1;
        NetInfo *ni = fnd->second.net;
        auto fc = crit.find(ni->name);
        if (fc == crit.end())
            return 0;
        for (size_t i = 0; i < ni->users.size(); i++)
            if (ni->users.at(i).cell == ci && ni->users.at(i).port == port)
                return i < fc->second.criticality.size() ? fc->second.criticality.at(i) : 0;
        return 0;
    };
    IdString ports[6] = {id_A1, id_A2, id_A3, id_A4, id_A5, id_A6};
    struct Move
    {
        CellInfo *ci;
        IdString from;
        bool swap;
    };
    std::vector<Move> moves;
    int alone = 0, direct_a6 = 0;
    for (auto &cp : cells) {
        CellInfo *ci = cp.second.get();
        if (ci->type != id_SLICE_LUTX || ci->bel == BelId() || ci->lutInfo.is_memory || ci->lutInfo.is_srl)
            continue;
        int z = locInfo(ci->bel).bel_data[ci->bel.index].z;
        if ((z & 0xF) != BEL_6LUT)
            continue;
        auto *lts = tileStatus[ci->bel.tile].lts;
        if (lts == nullptr || lts->cells[(z & ~0xF) | BEL_5LUT] != nullptr)
            continue;
        ++alone;
        float best = min_crit;
        int bi = -1;
        for (int i = 0; i < 5; i++) {
            float c = crit_of(ci, ports[i]);
            NetInfo *ni = get_net_or_empty(ci, ports[i]);
            if (ni == nullptr || ni->name == id("$PACKER_VCC_NET") || ni->name == id("$PACKER_GND_NET"))
                continue;
            if (c > best) {
                best = c;
                bi = i;
            }
        }
        if (bi < 0)
            continue;
        NetInfo *n6 = get_net_or_empty(ci, id_A6);
        if (n6 != nullptr && (n6->name == id("$PACKER_VCC_NET") || n6->name == id("$PACKER_GND_NET")))
            continue;
        if (direct_on()) {
            // NEXTPNR_DIRECT: A6 goes to the input it helps most, crit x (its delay off A6 - its delay on A6), where an
            // input whose driver reaches a pin of this LUT through a direct pip is priced at that pip (A6 ~100 ps; A5
            // ~160 ...), and otherwise at the placement estimate, A6 saving ~100 ps of site-pin delay on it
            auto gain = [&](int k) -> double {
                NetInfo *ni = get_net_or_empty(ci, ports[k]);
                if (ni == nullptr || ni->name == id("$PACKER_VCC_NET") || ni->name == id("$PACKER_GND_NET"))
                    return -1;
                size_t ui = 0;
                for (; ui < ni->users.size(); ui++)
                    if (ni->users.at(ui).cell == ci && ni->users.at(ui).port == ports[k])
                        break;
                if (ui == ni->users.size())
                    return -1;
                double gen = async_wire_estimate(getCtx(), ni, ni->users.at(ui), 0.288, false);
                if (gen < 0)
                    gen = 400;
                double off = -1;
                for (int j = 0; j < 5; j++) {
                    double d = direct_delay_to(getCtx(), ni, ci->bel, ports[j]);
                    if (d >= 0 && (off < 0 || d < off))
                        off = d;
                }
                if (off < 0)
                    off = gen;
                double on = direct_delay_to(getCtx(), ni, ci->bel, id_A6);
                if (on < 0)
                    on = std::max(100.0, gen - 100);
                return off - on;
            };
            double bs = 0;
            int bk = -1;
            for (int k = 0; k < 6; k++) {
                float c = crit_of(ci, ports[k]);
                if (c < min_crit)
                    continue;
                double g = gain(k);
                if (g <= 0)
                    continue;
                if (c * g > bs) {
                    bs = c * g;
                    bk = k;
                }
            }
            if (bk < 0 || bk == 5)
                continue;
            {
                NetInfo *nk = get_net_or_empty(ci, ports[bk]);
                if (nk != nullptr && direct_delay_to(getCtx(), nk, ci->bel, id_A6) >= 0)
                    ++direct_a6;
            }
            moves.push_back(Move{ci, ports[bk], n6 != nullptr});
            continue;
        }
        if (n6 != nullptr && crit_of(ci, id_A6) >= best)
            continue;
        moves.push_back(Move{ci, ports[bi], n6 != nullptr});
    }
    int moved = 0, swapped = 0;
    for (auto &m : moves) {
        CellInfo *ci = m.ci;
        IdString xa = id("X_ORIG_PORT_" + m.from.str(this)), x6 = id("X_ORIG_PORT_A6");
        NetInfo *na = get_net_or_empty(ci, m.from), *n6 = get_net_or_empty(ci, id_A6);
        bool has_xa = ci->attrs.count(xa), has_x6 = ci->attrs.count(x6);
        Property pa = has_xa ? ci->attrs.at(xa) : Property(), p6 = has_x6 ? ci->attrs.at(x6) : Property();
        disconnect_port(getCtx(), ci, m.from);
        if (!ci->ports.count(id_A6)) {
            ci->ports[id_A6].name = id_A6;
            ci->ports[id_A6].type = PORT_IN;
        }
        disconnect_port(getCtx(), ci, id_A6);
        connect_port(getCtx(), na, ci, id_A6);
        ci->attrs.erase(xa);
        ci->attrs.erase(x6);
        if (has_xa)
            ci->attrs[x6] = pa;
        if (m.swap && n6 != nullptr) {
            connect_port(getCtx(), n6, ci, m.from);
            if (has_x6)
                ci->attrs[xa] = p6;
            ++swapped;
        } else {
            ++moved;
        }
    }
    log_info("LUT A6: %d LUTs alone in their LUT6 slot; most critical input moved to A6 on %d, swapped with A6's on %d "
             "(NEXTPNR_LUT_A6, crit > %.2f)\n", alone, moved, swapped, min_crit);
    if (direct_on()) {
        // the critical connections into LUTs (crit >= min_crit) that sit on a direct pip after this pass
        int nconn = 0, ndir = 0, ndir6 = 0;
        for (auto &cp : cells) {
            CellInfo *ci = cp.second.get();
            if (ci->type != id_SLICE_LUTX || ci->bel == BelId())
                continue;
            for (int k = 0; k < 6; k++) {
                NetInfo *ni = get_net_or_empty(ci, ports[k]);
                if (ni == nullptr || crit_of(ci, ports[k]) < min_crit)
                    continue;
                ++nconn;
                double d = direct_delay_to(getCtx(), ni, ci->bel, ports[k]);
                if (d >= 0) {
                    ++ndir;
                    ndir6 += k == 5;
                }
            }
        }
        log_info("direct pips (NEXTPNR_DIRECT): A6 given to a direct-pip input on %d LUTs; %d of %d critical LUT inputs "
                 "(crit > %.2f) can take a direct pip from their driver, %d of them on A6\n", direct_a6, ndir, nconn,
                 min_crit, ndir6);
    }
}

bool Arch::route()
{
    assign_budget(getCtx(), true);
    if (lutPinDelayOn())
        setupLutPinWires();
    assignCriticalA6();
    std::string router = str_or_default(settings, id("router"), defaultRouter);
    // Route dedicated clocks BEFORE the Vcc flood.  The packer ties BUFGCTRL
    // CE0/S0/S1/IGNORE to $PACKER_VCC_NET, and routeVcc()'s uphill BFS to reach
    // those control pins greedily claims the adjacent clock-backbone wires
    // (CLK_BUFG_REBUF, HCLK_INT_INTERFACE, CK_BUFG_CASC).  If Vcc runs first it
    // locks the real clock out of its dedicated CCIO->CMT->HROW->CK_MUXED path,
    // forcing the IBUFDS->BUFG input onto a fabric IMUX pip that does not
    // deliver a working clock (dead design).  Clocks first; Vcc routes around
    // the LOCKED clock wires afterwards.
    // Lock any frozen hard-macro routing BEFORE routeClock and the general
    // router: macro-internal clock trees (BUFG spine included) come fully
    // bound from the fixed-routes file; routeClock then only fills in the
    // user clocks around the locked wires, and router2 treats everything
    // locked as immovable exactly like the clock spine.
    // routeClock FIRST so it has the full routing graph for the dedicated
    // clock backbone (IBUFDS_GTE2->BUFG etc.) exactly like the vanilla R0
    // flow -- locking macro data pips beforehand starves routeClock's
    // dedicated-resource search and the GT refclk arc falls to (and fails
    // in) router2.  Safe now that fixed-routes carries DATA nets only
    // (SIGNAL-typed); the macro clock trees are (re)built by routeClock.
    routeClock();
    {
        std::string fixed = str_or_default(settings, id("fixed-routes"), "");
        if (!fixed.empty())
            applyFixedRoutes(fixed);
    }
    // --route-clock-only: nextpnr routes just the dedicated clock backbone
    // (IBUFDS->BUFG input on CCIO->CMT->HROW->CK_MUXED, and BUFG->global) and
    // hands the placed-but-otherwise-unrouted design off to an external router
    // (RapidWright's classic 7-series Router) that fills in all general nets.
    if (settings.find(id("route-clock-only")) != settings.end()) {
        getCtx()->settings[getCtx()->id("route")] = 1;
        archInfoToAttributes();
        return true;
    }
    findSourceSinkLocations();

    bool result;
    if (router == "router1") {
        result = router1(getCtx(), Router1Cfg(getCtx()));
    } else if (router == "router2") {
        auto cfg = Router2Cfg(getCtx());
        cfg.bb_margin_x = 4;
        cfg.bb_margin_y = 4;
        cfg.backwards_max_iter = 200;
        cfg.perf_profile = true;
        lut_pin_routing = !lut_pin_wire.empty(); // NEXTPNR_LUT_PIN_DELAY: the router's costs only
        router2(getCtx(), cfg);
        lut_pin_routing = false;
        result = true;
    } else {
        log_error("Xilinx architecture does not support router '%s'\n", router.c_str());
    }
    // routeVcc as a FILL pass: run AFTER the main router so signal nets claim
    // their wires first, then bridge the constant (pwr/gnd) nets through whatever
    // real pips remain free (the BFS already gates on checkWireAvail/checkPipAvail).
    // Pre-router binding over-constrained routing and made router2 fail to route
    // address-path FF arcs (e.g. mem_addr O5->AFFMUX), so const-routed builds
    // exited 255; as a post-router fill it only consumes leftover resources.
    routeVcc();
    repairConstSinks();
    // asyncfpga3 npnr: size the kernel's delay lines in place on this route (xilinx/line_size.cc), before the LUT pin
    // permutation is made final
    if (router == "router2" && (getenv("NEXTPNR_SIZER") != nullptr || getenv("NEXTPNR_SIZE_SET") != nullptr))
        sizeLines();
    fixupRouting();
    // router1 runs its own final timing analysis; the router2 flow
    // historically ended without one, so the last "Max frequency" lines the
    // user saw were the placer's pre-route ESTIMATES (printed mid-flow by
    // placer1's refinement pass) presented as the result.  Analyse the
    // actually-routed design: real net delays, per-clock Fmax, and the
    // critical path breakdown.
    // The final timing analysis charges every LUT input pin's site-pin delay (asyncfpga3 npnr, 2026-12-02, the owner:
    // "just fix the report"): each physical pin's site wire carries its prjxray site-pin delay (A1 516 .. A6 5 ps, as
    // NEXTPNR_LUT_PIN_DELAY charges the router), which the judge's SDF and the silicon charge; the stock report
    // charged none, so a pin-blind route reported faster than it is and a pin-aware one slower (437 flow v15 / v16
    // routes: pin-blind 104.5 / 96.4 MHz median bench clock, pin-inclusive 79.8 / 90.1).  Only this report: the
    // route, the SDF and every later delay are as before.  NEXTPNR_LUT_PIN_STA=0: the old pin-blind report.
    if (router == "router2") {
        const char *e = getenv("NEXTPNR_LUT_PIN_STA");
        const bool pins = e == nullptr || atoi(e) != 0;
        if (pins) {
            if (lut_pin_wire.empty())
                setupLutPinWires();
            log_info("Final timing analysis: each LUT input pin's site-pin delay charged (NEXTPNR_LUT_PIN_STA=0: not)\n");
            lut_pin_routing = true;
        }
        timing_analysis(getCtx(), true /* slack_histogram */, true /* print_fmax */, true /* print_path */,
                        false /* warn_on_failure */);
        lut_pin_routing = false;
    }
    async_period(getCtx(), "after routing");
    direct_report(getCtx());
    // NEXTPNR_ASYNC_DPATH_LOG=3: one more criticality pass on the routed delays, so DPATH logs each unit's longest data
    // path as routed (during routing it is computed once, before any net has wires)
    if (const char *e = getenv("NEXTPNR_ASYNC_DPATH_LOG"))
        if (atoi(e) >= 3) {
            NetCriticalityMap tmp;
            get_criticalities(getCtx(), &tmp);
        }
    getCtx()->settings[getCtx()->id("route")] = 1;
    archInfoToAttributes();
    return result;
}

std::string Arch::getPackagePinSite(const std::string &pin) const
{
    if (pin_to_site.empty()) {
        for (int t = 0; t < chip_info->num_tiles; t++) {
            auto &tile = chip_info->tile_insts[t];
            for (int s = 0; s < tile.num_sites; s++) {
                auto &site = tile.site_insts[s];
                if (site.pin[0] != '\0' && site.pin[0] != '.')
                    pin_to_site[site.pin.get()] = site.name.get();
            }
        }
    }
    auto site_iter = pin_to_site.find(pin);
    return site_iter != pin_to_site.end() ? site_iter->second : "";
}

std::string Arch::getBelPackagePin(BelId bel) const
{
    int s = locInfo(bel).bel_data[bel.index].site;
    NPNR_ASSERT(s != -1);
    auto &tile = chip_info->tile_insts[bel.tile];
    auto &site = tile.site_insts[s];
    return site.pin.get();
}

// -----------------------------------------------------------------------

std::vector<GraphicElement> Arch::getDecalGraphics(DecalId decal) const
{
    std::vector<GraphicElement> ret;

    const float lut6_x0 = 0.9;
    const float lut6_x1 = 0.92;
    const float lut6_y0 = 0.1;
    const float lut6_y1 = 0.16;
    const float lut5_x0 = 0.905;
    const float lut5_x1 = 0.915;
    const float lut5_y0 = 0.11;
    const float lut5_y1 = 0.15;
    const float lut_spacing = 0.1;

    const float ff1_x0 = 0.96;
    const float ff1_x1 = 0.98;
    const float ff1_y0 = 0.1;
    const float ff1_y1 = 0.12;
    const float ff2_x0 = 0.96;
    const float ff2_x1 = 0.98;
    const float ff2_y0 = 0.16;
    const float ff2_y1 = 0.18;
    const float ff_spacing = 0.1;

    if (decal.type == DecalId::TYPE_BEL) {
        auto style = decal.active ? GraphicElement::STYLE_ACTIVE : GraphicElement::STYLE_INACTIVE;
        auto bel_data = chip_info->tile_types[decal.tile_type].bel_data[decal.index];
        if (bel_data.type == ID_SLICE_LUTX) {
            int z = bel_data.z >> 4;
            if ((bel_data.z & 0xF) == BEL_5LUT) {
                ret.emplace_back(GraphicElement::TYPE_BOX, style, lut5_x0, lut5_y0 + lut_spacing * z, lut5_x1,
                                 lut5_y1 + lut_spacing * z, 1);
            } else {
                ret.emplace_back(GraphicElement::TYPE_BOX, style, lut6_x0, lut6_y0 + lut_spacing * z, lut6_x1,
                                 lut6_y1 + lut_spacing * z, 1);
            }
        } else if (bel_data.type == ID_SLICE_FFX) {
            int z = bel_data.z >> 4;
            if ((bel_data.z & 0xF) == BEL_FF2) {
                ret.emplace_back(GraphicElement::TYPE_BOX, style, ff2_x0, ff2_y0 + ff_spacing * z, ff2_x1,
                                 ff2_y1 + lut_spacing * z, 1);
            } else {
                ret.emplace_back(GraphicElement::TYPE_BOX, style, ff1_x0, ff1_y0 + ff_spacing * z, ff1_x1,
                                 ff1_y1 + ff_spacing * z, 1);
            }
        }
    }

    const float swb_x0 = 0.2;
    const float swb_x1 = 0.7;
    const float swb_y0 = 0.2;
    const float swb_y1 = 0.7;
    const float wire_len = 0.03;
    const float wire_space = 0.001;
    const float wire_margin = 0.005;

    if (decal.type == DecalId::TYPE_WIRE) {
        WireId wire;
        wire.tile = decal.tile_type;
        wire.index = decal.index;
        auto style = decal.active ? GraphicElement::STYLE_ACTIVE : GraphicElement::STYLE_INACTIVE;

        int wire_tile = (wire.tile == -1) ? 0 : wire.tile;
        int wires_per_side = int(((swb_x1 - swb_x0) - 2 * wire_margin) / wire_space);

        for (auto w : getTileWireRange(wire)) {
            const auto &wire_data = locInfo(w).wire_data[w.index];
            if (wire_data.site != -1)
                continue;
            int wx = (w.tile % chip_info->width) - (wire_tile % chip_info->width),
                wy = (w.tile / chip_info->width) - (wire_tile / chip_info->width);
            int side = w.index / wires_per_side;
            int offset = w.index % wires_per_side;
            if (side == 1 || side == 3) {
                float y = wy + swb_y0 + wire_margin + offset * wire_space;
                ret.emplace_back(GraphicElement::TYPE_LINE, style, wx + ((side == 3) ? swb_x1 : (swb_x0 - wire_len)), y,
                                 wx + ((side == 3) ? (swb_x1 + wire_len) : swb_x0), y, 1);
            } else if (side == 0 || side == 2) {
                float x = wx + swb_x0 + wire_margin + offset * wire_space;
                ret.emplace_back(GraphicElement::TYPE_LINE, style, x, wy + ((side == 2) ? swb_y1 : (swb_y0 - wire_len)),
                                 x, wy + ((side == 2) ? (swb_y1 + wire_len) : swb_y0), 1);
            }
        }
    }

    return ret;
}

DecalXY Arch::getBelDecal(BelId bel) const
{
    DecalXY decalxy;
    decalxy.decal.type = DecalId::TYPE_BEL;
    decalxy.decal.index = bel.index;
    decalxy.decal.tile_type = chip_info->tile_insts[bel.tile].type;
    decalxy.decal.active = getBoundBelCell(bel) != nullptr;
    decalxy.x = bel.tile % chip_info->width;
    decalxy.y = bel.tile / chip_info->width;
    return decalxy;
}

DecalXY Arch::getWireDecal(WireId wire) const
{
    DecalXY decalxy;
    decalxy.decal.type = DecalId::TYPE_WIRE;
    decalxy.decal.index = wire.index;
    decalxy.decal.tile_type = wire.tile;
    decalxy.decal.active = getBoundWireNet(wire) != nullptr;
    int wire_tile = (wire.tile == -1) ? 0 : wire.tile;
    decalxy.x = wire_tile % chip_info->width;
    decalxy.y = wire_tile / chip_info->width;
    return decalxy;
}

DecalXY Arch::getPipDecal(PipId pip) const { return {}; };

DecalXY Arch::getGroupDecal(GroupId pip) const { return {}; };

// -----------------------------------------------------------------------

IdString Arch::dspStripBusIndex(IdString port) const
{
    const std::string &s = port.str(this);
    size_t n = s.size();
    while (n > 0 && s[n - 1] >= '0' && s[n - 1] <= '9')
        --n;
    return id(s.substr(0, n));
}

bool Arch::dsp48e1IsCombinational(const CellInfo *cell) const
{
    // Combinational only if every internal register is bypassed. Params are
    // stored as binary strings; any '1' bit means the register is enabled.
    static const char *regs[] = {"AREG", "BREG",  "CREG", "DREG",    "ADREG",
                                 "MREG", "PREG",  "ACASCREG", "BCASCREG"};
    for (const char *r : regs) {
        auto it = cell->params.find(id(r));
        // Property::as_bool() handles the numeric (bit-string) params without
        // asserting is_string; any non-zero register value means it's enabled.
        if (it != cell->params.end() && it->second.as_bool())
            return false;
    }
    return true;
}

double Arch::dsp48e1CombInputDelayNS(IdString base) const
{
    // Conservative propagation delay from a DSP48E1 data input to any timed
    // output: worst case over the prjxray DSP_R.sdf combinational variants
    // (all internal registers bypassed). 0.0 == not a combinational data input.
    const std::string &s = base.str(this);
    if (s == "A") return 5.40;
    if (s == "ACIN") return 5.20;
    if (s == "INMODE") return 5.48;
    if (s == "D") return 5.05;
    if (s == "B") return 3.85;
    if (s == "BCIN") return 3.61;
    if (s == "OPMODE") return 2.52;
    if (s == "ALUMODE") return 2.29;
    if (s == "CARRYINSEL") return 2.11;
    if (s == "C") return 2.02;
    if (s == "MULTSIGNIN") return 1.71;
    if (s == "PCIN") return 1.71;
    if (s == "CARRYIN") return 1.61;
    if (s == "CARRYCASCIN") return 1.34;
    return 0.0;
}

bool Arch::dsp48e1IsTimedOutput(IdString base) const
{
    const std::string &s = base.str(this);
    return s == "P" || s == "PCOUT" || s == "CARRYOUT" || s == "CARRYCASCOUT" ||
           s == "MULTSIGNOUT" || s == "PATTERNDETECT" || s == "PATTERNBDETECT" ||
           s == "OVERFLOW" || s == "UNDERFLOW" || s == "ACOUT" || s == "BCOUT";
}

bool Arch::getCellDelay(const CellInfo *cell, IdString fromPort, IdString toPort, DelayInfo &delay) const
{
    int tt_id = -1, inst_id = -1;
    if (cell->bel != BelId()) {
        tt_id = locInfo(cell->bel).timing_index;
        inst_id = locInfo(cell->bel).bel_data[cell->bel.index].timing_inst;
    }

    if (cell->type == id_SLICE_LUTX) {
        // Fractured LUT pairs share their physical input pins: the
        // post-placement and post-routing legalisation bind a shared pin to
        // BOTH cells of the pair and erase the X_ORIG_PORT_<pin> attribute
        // on the cell whose logical function does not use it (it can even
        // end up bound to the cell's own output net). Such a pin has no arc
        // through THIS lut; reporting one creates false combinational
        // cycles that deadlock the timing walk post-route.
        if (fromPort == id_A1 || fromPort == id_A2 || fromPort == id_A3 || fromPort == id_A4 ||
            fromPort == id_A5 || fromPort == id_A6) {
            auto orig = cell->attrs.find(id("X_ORIG_PORT_" + fromPort.str(this)));
            if (orig == cell->attrs.end() || orig->second.str.empty())
                return false;
        }
        if (xc7 && inst_id != -1) {
            int z = locInfo(cell->bel).bel_data[cell->bel.index].z;
            IdString tiletype = getBelTileType(cell->bel);
            bool is_lut5 = (z & 0xF) == BEL_5LUT;
            bool is_slicem = (tiletype == id_CLBLM_L || tiletype == ID_CLBLM_R) && (z < 64);
            IdString variant = is_slicem ? (is_lut5 ? id("LUT_OR_MEM5LRAM") : id("LUT_OR_MEM6LRAM"))
                                         : (is_lut5 ? id("LUT5") : id("LUT6"));

            if (fromPort == id_CLK)
                return false;
            return xc7_cell_timing_lookup(tt_id, inst_id, variant, (is_lut5 && fromPort == id_A6) ? id_A5 : fromPort,
                                          (is_lut5 && toPort == id_O6) ? id_O5 : toPort, delay);
        }

        if (fromPort == id_A1 || fromPort == id_A2 || fromPort == id_A3 || fromPort == id_A4 || fromPort == id_A5 ||
            fromPort == id_A6) {
            if (toPort == id_O5 || toPort == id_O6) {
                delay.delay = 200; // FIXME
                return true;
            }
        }
    } else if (cell->type == id_CARRY4) {
        if (xc7 && inst_id != -1) {
            return xc7_cell_timing_lookup(tt_id, inst_id, id("CARRY4"), fromPort, toPort, delay);
        }
    } else if (cell->type == id_F7MUX || cell->type == id_F8MUX || cell->type == id_F9MUX ||
               cell->type == id("SELMUX2_1")) {
        if (xc7 && inst_id != -1) {
            return xc7_cell_timing_lookup(tt_id, inst_id, cell->type, fromPort, toPort, delay);
        }
        delay.delay = 100;
        return true;
    } else if (cell->type == id_BUFGCTRL) {
        if (fromPort == id("I0") || fromPort == id("I1"))
            if (toPort == id("O")) {
                delay.delay = 200; // FIXME
                return true;
            }
    } else if (cell->type == id("DSP48E1_DSP48E1")) {
        // Combinational DSP48E1 (Phase 1). getPortTimingClass leaves any
        // registered config as TMG_IGNORE, so this is only reached when the
        // DSP is fully combinational. Conservative per-input delay; the
        // accurate per-variant chipdb model is Phase 2. Upstream PR material.
        if (!dsp48e1IsCombinational(cell))
            return false;
        double d = dsp48e1CombInputDelayNS(dspStripBusIndex(fromPort));
        if (d <= 0.0 || !dsp48e1IsTimedOutput(dspStripBusIndex(toPort)))
            return false;
        delay = getDelayFromNS(d);
        return true;
    }
    return false;
}

TimingPortClass Arch::getPortTimingClass(const CellInfo *cell, IdString port, int &clockInfoCount) const
{
    if (cell->type == id_SLICE_LUTX) {
        if (get_net_or_empty(cell, id_O5) == nullptr && get_net_or_empty(cell, id_O6) == nullptr)
            return TMG_IGNORE;
        if (port == id_A1 || port == id_A2 || port == id_A3 || port == id_A4 || port == id_A5 || port == id_A6)
            return TMG_COMB_INPUT;
        else if (port == id_O5 || port == id_O6)
            return TMG_COMB_OUTPUT;
    } else if (cell->type == id_CARRY4 && cell->bel != BelId()) {
        return cell->ports.at(port).type == PORT_OUT ? TMG_COMB_OUTPUT : TMG_COMB_INPUT;
    } else if (cell->type == id_SLICE_FFX) {
        if (port == (xc7 ? id_CK : id_CLK))
            return TMG_CLOCK_INPUT;
        else if (port == id_Q) {
            clockInfoCount = 1;
            return TMG_REGISTER_OUTPUT;
        } else {
            clockInfoCount = 1;
            return TMG_REGISTER_INPUT;
        }
    } else if (cell->type == id_F7MUX || cell->type == id_F8MUX || cell->type == id_F9MUX ||
               cell->type == id("SELMUX2_1")) {
        if (port == id_OUT)
            return TMG_COMB_OUTPUT;
        else
            return TMG_COMB_INPUT;
    } else if (cell->type == id_IOB_IBUFCTRL) {
        if (port == id("O"))
            return TMG_STARTPOINT;
    } else if (cell->type == id_IOB_OUTBUF) {
        if (port == id("I"))
            return TMG_ENDPOINT;
    } else if (cell->type == id_BUFGCTRL) {
        if (port == id("I0") || port == id("I1"))
            return TMG_COMB_INPUT;
        if (port == id("O"))
            return TMG_COMB_OUTPUT;
    } else if (cell->type == id("DSP48E1_DSP48E1")) {
        // Phase 1: only the fully-combinational DSP48E1. Registered configs
        // stay transparent (TMG_IGNORE) exactly as before -> no regression.
        if (!dsp48e1IsCombinational(cell))
            return TMG_IGNORE;
        IdString base = dspStripBusIndex(port);
        if (dsp48e1IsTimedOutput(base))
            return TMG_COMB_OUTPUT;
        if (dsp48e1CombInputDelayNS(base) > 0.0)
            return TMG_COMB_INPUT;
        return TMG_IGNORE; // CLK / CE* / RST* / config pins
    }
    return TMG_IGNORE;
}

TimingClockingInfo Arch::getPortClockingInfo(const CellInfo *cell, IdString port, int index) const
{
    TimingClockingInfo info;
    info.setup = getDelayFromNS(0.1);
    info.hold = getDelayFromNS(0.1);
    info.clockToQ = getDelayFromNS(0.1);
    info.clock_port = xc7 ? id_CK : id_CLK;
    info.edge = RISING_EDGE;
    if (xc7 && cell->type == id_SLICE_FFX && cell->bel != BelId()) {
        // Slice flop timing from the prjxray CLB model. The main FFs
        // (AFF..DFF, BEL_FF) are the REG_INIT_FF variant, the 5FFs
        // (BEL_FF2) the FF_INIT variant; both are keyed on the slice
        // instance. Ports there are CLK/DIN/CE/Q; ours CK/D/CE/Q.
        int tt_id = locInfo(cell->bel).timing_index;
        int inst_id = locInfo(cell->bel).bel_data[cell->bel.index].timing_inst;
        int z = locInfo(cell->bel).bel_data[cell->bel.index].z;
        IdString variant = ((z & 0xF) == BEL_FF2) ? id("FF_INIT") : id("REG_INIT_FF");
        IdString clk = id("CLK");
        DelayInfo d;
        if (xc7_cell_timing_lookup(tt_id, inst_id, variant, clk, id_Q, d))
            info.clockToQ = d;
        IdString sig;
        if (port == id_D)
            sig = id("DIN");
        else if (port == id_CE)
            sig = id_CE;
        if (sig != IdString()) {
            if (xc7_cell_check_lookup(tt_id, inst_id, variant, TIMING_CHECK_SETUP, sig, clk, d))
                info.setup = d;
            if (xc7_cell_check_lookup(tt_id, inst_id, variant, TIMING_CHECK_HOLD, sig, clk, d))
                info.hold = d;
        }
    }
    return info;
}

int Arch::getHclkForIob(BelId pad)
{
    std::string tiletype = getBelTileType(pad).str(this);
    int ioi = pad.tile;
    // Find the IOI for IOB
    if (boost::starts_with(tiletype, "LIOB"))
        ioi += 1;
    else if (boost::starts_with(tiletype, "RIOB") ||
             boost::starts_with(tiletype, "GTP_") ||
             boost::starts_with(tiletype, "GTX_")) {
        ioi -= 1;
    } else {
        std::string message = "unknown IOB side of tile type " + tiletype;
        NPNR_ASSERT_FALSE(message.c_str());
    }
    return getHclkForIoi(ioi);
}

int Arch::getHclkForIoi(int ioi)
{
    // Find a wire driven by the HCLK
    WireId ioclk0;
    auto &td = chip_info->tile_types[chip_info->tile_insts[ioi].type];
    for (int i = 0; i < td.num_wires; i++) {
        std::string name = IdString(td.wire_data[i].name).str(this);
        if (name == "IOI_IOCLK0" || name == "IOI_SING_IOCLK0") {
            ioclk0 = canonicalWireId(chip_info, ioi, i);
            break;
        }
    }
    NPNR_ASSERT(ioclk0 != WireId());
    for (auto uh : getPipsUphill(ioclk0))
        return uh.tile;
    NPNR_ASSERT_FALSE("failed to find HCLK pips");
}
namespace {
template <typename Tres, typename Tgetter, typename Tkey>
boost::optional<const Tres &> db_binary_search(const Tres *list, int count, Tgetter key_getter, Tkey key)
{
    if (count < 7) {
        for (int i = 0; i < count; i++) {
            if (key_getter(list[i]) == key) {
                return boost::optional<const Tres &>(list[i]);
            }
        }
    } else {
        int b = 0, e = count - 1;
        while (b <= e) {
            int i = (b + e) / 2;
            if (key_getter(list[i]) == key) {
                return boost::optional<const Tres &>(list[i]);
            }
            if (key_getter(list[i]) > key)
                e = i - 1;
            else
                b = i + 1;
        }
    }
    return {};
}
} // namespace

bool Arch::xc7_cell_timing_lookup(int tt_id, int inst_id, IdString variant, IdString from_port, IdString to_port,
                                  DelayInfo &delay) const
{
    if (tt_id == -1 || inst_id == -1)
        return false;
    const InstanceTimingPOD &inst = chip_info->timing_data->tile_cell_timings[tt_id].instances[inst_id];
    auto found_var = db_binary_search(
            inst.celltypes.get(), inst.num_celltypes, [](const CellTimingPOD &ct) { return ct.variant_name; },
            variant.index);
    if (!found_var)
        return false;

    const CellTimingPOD &ct = *found_var;
    auto found_delay = db_binary_search(
            ct.delays.get(), ct.num_delays,
            [](const CellPropDelayPOD &ct) { return std::make_pair(ct.to_port, ct.from_port); },
            std::make_pair(to_port.index, from_port.index));
    if (!found_delay)
        return false;
    delay.delay = found_delay->max_delay;
    return true;
}

bool Arch::xc7_cell_check_lookup(int tt_id, int inst_id, IdString variant, TimingCheckType type, IdString sig_port,
                                 IdString clock_port, DelayInfo &value) const
{
    if (tt_id == -1 || inst_id == -1)
        return false;
    const InstanceTimingPOD &inst = chip_info->timing_data->tile_cell_timings[tt_id].instances[inst_id];
    auto found_var = db_binary_search(
            inst.celltypes.get(), inst.num_celltypes, [](const CellTimingPOD &ct) { return ct.variant_name; },
            variant.index);
    if (!found_var)
        return false;
    const CellTimingPOD &ct = *found_var;
    // Checks are sorted by (sig_port, clock_port) only; setup and hold for
    // the same pin pair are adjacent, so scan the run.
    for (int i = 0; i < ct.num_checks; i++) {
        const CellTimingCheckPOD &chk = ct.checks[i];
        if (chk.sig_port == sig_port.index && chk.clock_port == clock_port.index && chk.check_type == type) {
            value.delay = chk.max_value;
            return true;
        }
    }
    return false;
}

#ifdef WITH_HEAP
const std::string Arch::defaultPlacer = "heap";
#else
const std::string Arch::defaultPlacer = "sa";
#endif

const std::vector<std::string> Arch::availablePlacers = {"sa",
#ifdef WITH_HEAP
                                                         "heap"
#endif
};

const std::string Arch::defaultRouter = "router2";
const std::vector<std::string> Arch::availableRouters = {"router1", "router2"};

NEXTPNR_NAMESPACE_END
