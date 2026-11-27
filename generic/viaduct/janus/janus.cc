/*
 * janus: the viaduct uarch of the Janus C-slowed fabric.
 *
 * The routing graph comes from the `janus arch v1` file the Janus Scala build emits (janus.fabric.ArchFile),
 * passed as `--vopt arch=<file>`. The bitstream is assembled in Scala from nextpnr's `--write` JSON.
 *
 * With `--vopt delays=<file>`, a `janus delays v1` table measured on the hardened fabric, pips and cells get its
 * delays and every register its clock, so nextpnr's timing analysis applies.
 */

#include <cmath>
#include <fstream>
#include <set>
#include <sstream>

#include "log.h"
#include "nextpnr.h"
#include "util.h"
#include "viaduct_api.h"
#include "viaduct_helpers.h"

#define GEN_INIT_CONSTIDS
#define VIADUCT_CONSTIDS "viaduct/janus/constids.inc"
#include "viaduct_constids.h"

NEXTPNR_NAMESPACE_BEGIN

namespace {
struct JanusImpl : ViaductAPI
{
    JanusImpl(const dict<std::string, std::string> &args) : args(args) {}

    void init(Context *ctx) override
    {
        init_uarch_constids(ctx);
        ViaductAPI::init(ctx);
        if (!args.count("arch"))
            log_error("janus: missing --vopt arch=<file>\n");
        id_ibuf = ctx->id("$nextpnr_ibuf");
        id_obuf = ctx->id("$nextpnr_obuf");
        for (int k = 0; k < K; k++) {
            id_lut_in.push_back(ctx->idf("I%d", k));
            id_lc_in.push_back(ctx->idf("in[%d]", k));
        }
        read_arch(args.at("arch"));
        if (timed) {
            // The router's penalties are tuned to the default 0.1 per tile.
            float scale = tile_delay / ctx->args.delayScale;
            ctx->ripup_penalty *= scale;
            ctx->delay_epsilon *= scale;
        }
        // Generic sizes its per-tile tables only as far as bels go, the U-turn edge tiles have none.
        ctx->tileBelDimZ.resize(width);
        ctx->tilePipDimZ.resize(width);
        ctx->bels_by_tile.resize(width);
        for (int x = 0; x < width; x++) {
            ctx->tileBelDimZ[x].resize(height);
            ctx->tilePipDimZ[x].resize(height);
            ctx->bels_by_tile[x].resize(height);
        }
    }

    BoundingBox getRouteBoundingBox(WireId src, WireId dst) const override
    {
        // The device is small and routes around the ring often leave the src/dst box.
        BoundingBox bb;
        bb.x0 = 0;
        bb.y0 = 0;
        bb.x1 = width - 1;
        bb.y1 = height - 1;
        return bb;
    }

    delay_t estimateDelay(WireId src, WireId dst) const override
    {
        if (!timed)
            return ViaductAPI::estimateDelay(src, dst);
        const WireInfo &s = ctx->wire_info(src), &d = ctx->wire_info(dst);
        return (abs(s.x - d.x) + abs(s.y - d.y)) * tile_delay;
    }

    delay_t predictDelay(BelId src_bel, IdString src_pin, BelId dst_bel, IdString dst_pin) const override
    {
        if (!timed)
            return ViaductAPI::predictDelay(src_bel, src_pin, dst_bel, dst_pin);
        Loc s = ctx->getBelLocation(src_bel), d = ctx->getBelLocation(dst_bel);
        return (abs(s.x - d.x) + abs(s.y - d.y)) * tile_delay;
    }

    void pack() override
    {
        pack_hard();
        NetInfo *clk = pack_clock();
        pack_io();
        pack_logic();
        pack_constants();
        for (auto &cell : ctx->cells)
            if (!bel_pins.count(cell.second->type))
                log_error("janus: cell '%s' of type '%s' has no Janus bel\n", ctx->nameOf(cell.second.get()),
                          cell.second->type.c_str(ctx));
        if (timed)
            pack_timing(clk);
    }

  private:
    static constexpr int K = 3;
    dict<std::string, std::string> args;
    IdString id_ibuf, id_obuf;
    // JANUS_LUT3 inputs and the LogicCell inputs they become.
    std::vector<IdString> id_lut_in, id_lc_in;
    CellInfo *const_cells[2] = {nullptr, nullptr};
    int width = 0, height = 0;
    dict<std::string, WireId> wires;
    dict<std::string, BelId> bels;
    // Constant wires and the level each holds.
    dict<WireId, bool> const_wires;
    // Per bel type and input pin, the constants its mux offers.
    dict<std::pair<IdString, IdString>, std::set<bool>> pin_consts;
    // The pins of every bel type.
    dict<IdString, pool<IdString>> bel_pins;
    // The hard block cells, clocked like the flip-flops.
    std::vector<CellInfo *> hard_cells;

    // The arcs of a bel or cell: clock to output, input to register (setup) and input to output.
    struct Arcs
    {
        dict<IdString, delay_t> c, s;
        dict<std::pair<IdString, IdString>, delay_t> d;
    };
    // Whether a delays file is given, and what it holds.
    bool timed = false;
    dict<std::pair<WireId, WireId>, delay_t> pip_delays;
    dict<BelId, Arcs> bel_arcs;
    // A LogicCell's arcs from its logical inputs, comb and registered. The physical input's share of the LUT delay
    // above the fastest, `lut_base`, rides on the swap pips.
    delay_t lut_base = 0;
    Arcs logic_arcs[2];
    // The mean delay of a pip into a link wire, a tile hop for the estimates.
    delay_t tile_delay = 0;

    std::vector<CellInfo *> cells_of(IdString type)
    {
        std::vector<CellInfo *> r;
        for (auto &cell : ctx->cells)
            if (cell.second->type == type)
                r.push_back(cell.second.get());
        return r;
    }

    void erase(CellInfo *ci)
    {
        IdString n = ci->name;
        ctx->cells.erase(n);
    }

    // A core's hard block is a `JANUS_<type>` cell of a bel type, its pins named as the bel's. Its other inputs but
    // the clock are settings the bitstream fixes: each must be constant and becomes a param named after its port.
    void pack_hard()
    {
        for (auto &cell : ctx->cells) {
            CellInfo *ci = cell.second.get();
            const std::string &type = ci->type.str(ctx);
            if (type.rfind("JANUS_", 0) != 0)
                continue;
            auto pins = bel_pins.find(ctx->id(type.substr(6)));
            if (pins == bel_pins.end())
                continue;
            ci->type = pins->first;
            hard_cells.push_back(ci);
            dict<IdString, std::pair<uint64_t, int>> settings;
            std::vector<IdString> ports;
            for (auto &port : ci->ports)
                if (port.first != id_clock && !pins->second.count(port.first))
                    ports.push_back(port.first);
            for (IdString port : ports) {
                const std::string &n = port.str(ctx);
                NetInfo *net = ci->getPort(port);
                CellInfo *drv = net ? net->driver.cell : nullptr;
                if (ci->ports.at(port).type != PORT_IN || !drv || !drv->type.in(id_VCC, id_GND))
                    log_error("janus: '%s' sets %s from a signal, settings must be constants\n", ctx->nameOf(ci),
                              n.c_str());
                // A multi-bit port arrives as `<name>[<bit>]`.
                size_t open = n.find('[');
                int bit = open == std::string::npos ? 0 : std::stoi(n.substr(open + 1));
                auto &[value, width] = settings[ctx->id(n.substr(0, open))];
                if (drv->type == id_VCC)
                    value |= uint64_t(1) << bit;
                width = std::max(width, bit + 1);
                ci->disconnectPort(port);
                ci->ports.erase(port);
            }
            for (auto &[name, s] : settings)
                ci->params[name] = Property(int64_t(s.first), s.second);
        }
    }

    // The fabric clock is implicit: the one net clocking every flip-flop and hard block must be a top input, which
    // is dropped. The net stays, without users, and is returned.
    NetInfo *pack_clock()
    {
        std::vector<PortRef> clocked;
        for (CellInfo *ff : cells_of(id_JANUS_DFFE))
            clocked.push_back(PortRef{ff, id_C});
        for (CellInfo *hb : hard_cells)
            clocked.push_back(PortRef{hb, id_clock});
        NetInfo *clk = nullptr;
        for (auto &ref : clocked) {
            NetInfo *c = ref.cell->getPort(ref.port);
            if (!c)
                log_error("janus: '%s' has no clock\n", ctx->nameOf(ref.cell));
            if (clk && c != clk)
                log_error("janus: cells on clocks '%s' and '%s', the fabric has one\n", ctx->nameOf(clk),
                          ctx->nameOf(c));
            clk = c;
        }
        if (!clk)
            return nullptr;
        CellInfo *drv = clk->driver.cell;
        if (!drv || drv->type != id_ibuf)
            log_error("janus: clock '%s' is not a top-level input\n", ctx->nameOf(clk));
        for (auto &usr : clk->users)
            if (std::none_of(clocked.begin(), clocked.end(),
                             [&](const PortRef &r) { return r.cell == usr.cell && r.port == usr.port; }))
                log_error("janus: clock '%s' also drives %s.%s\n", ctx->nameOf(clk), ctx->nameOf(usr.cell),
                          usr.port.c_str(ctx));
        for (auto &ref : clocked) {
            ref.cell->disconnectPort(ref.port);
            ref.cell->ports.erase(ref.port);
        }
        drv->disconnectPort(id_O);
        erase(drv);
        return clk;
    }

    // nextpnr's top-port buffers become pins of the bels the `pins` file binds them to, one `<port bit> <bel> <pin>`
    // per line. Every port must be bound but unused inputs, which are dropped (the clock of a core without registers).
    void pack_io()
    {
        dict<IdString, std::pair<BelId, IdString>> pins = read_pins();
        dict<BelId, CellInfo *> cells;
        std::vector<CellInfo *> bufs = cells_of(id_ibuf);
        for (CellInfo *ci : cells_of(id_obuf))
            bufs.push_back(ci);
        for (CellInfo *buf : bufs) {
            auto it = pins.find(buf->name);
            NetInfo *o = buf->getPort(id_O);
            if (it == pins.end() && buf->type == id_ibuf && (!o || o->users.empty())) {
                buf->disconnectPort(id_O);
                erase(buf);
                continue;
            }
            if (it == pins.end())
                log_error("janus: port '%s' is not bound to a pin\n", ctx->nameOf(buf));
            auto [bel, pin] = it->second;
            pins.erase(it);
            bool input = buf->type == id_ibuf;
            if (ctx->getBelPinType(bel, pin) != (input ? PORT_OUT : PORT_IN))
                log_error("janus: %s '%s' is bound to %s pin '%s', which goes the other way\n",
                          input ? "input" : "output", ctx->nameOf(buf), ctx->nameOfBel(bel), pin.c_str(ctx));
            CellInfo *&cell = cells[bel];
            if (!cell) {
                cell = ctx->createCell(ctx->idf("$janus$%s", ctx->nameOfBel(bel)), ctx->getBelType(bel));
                cell->attrs[id_BEL] = ctx->getBelName(bel).str(ctx);
            }
            if (cell->ports.count(pin))
                log_error("janus: '%s' is bound to %s pin '%s', which is already bound\n", ctx->nameOf(buf),
                          ctx->nameOfBel(bel), pin.c_str(ctx));
            if (input) {
                cell->addOutput(pin);
                buf->movePortTo(id_O, cell, pin);
            } else {
                cell->addInput(pin);
                buf->movePortTo(id_I, cell, pin);
            }
            erase(buf);
        }
        for (auto &[port, bp] : pins)
            log_error("janus: the pins file binds '%s', which is not a top-level port\n", port.c_str(ctx));
        // A pad ignores `out[k]` while `oe[k]` is low, so with `oe[k]` tied low it needs no constant LogicCell or
        // route.
        for (auto &[bel, cell] : cells) {
            if (cell->type != id_Gpio)
                continue;
            for (int k = 0; cell->ports.count(ctx->idf("oe[%d]", k)); k++) {
                NetInfo *oe = cell->getPort(ctx->idf("oe[%d]", k));
                if (oe && oe->driver.cell && oe->driver.cell->type == id_GND)
                    cell->disconnectPort(ctx->idf("out[%d]", k));
            }
        }
    }

    dict<IdString, std::pair<BelId, IdString>> read_pins()
    {
        dict<IdString, std::pair<BelId, IdString>> pins;
        if (!args.count("pins"))
            return pins;
        std::ifstream in(args.at("pins"));
        if (!in)
            log_error("janus: cannot open %s\n", args.at("pins").c_str());
        std::string port, bel, pin;
        while (in >> port >> bel >> pin) {
            auto b = bels.find(bel);
            if (b == bels.end())
                log_error("janus: the pins file binds '%s' to the unknown bel '%s'\n", port.c_str(), bel.c_str());
            auto bel_pins = ctx->getBelPins(b->second);
            if (std::find(bel_pins.begin(), bel_pins.end(), ctx->id(pin)) == bel_pins.end())
                log_error("janus: the pins file binds '%s' to '%s', which has no pin '%s'\n", port.c_str(),
                          bel.c_str(), pin.c_str());
            pins[ctx->id(port)] = {b->second, ctx->id(pin)};
        }
        return pins;
    }

    // A LogicCell is a LUT, its output registered (OUTQ) or not. A flip-flop takes the LUT that feeds only it, or
    // else a passthrough LUT.
    void pack_logic()
    {
        for (CellInfo *ff : cells_of(id_JANUS_DFFE)) {
            CellInfo *lc = ctx->createCell(ctx->idf("%s$lc", ff->name.c_str(ctx)), id_LogicCell);
            NetInfo *d = ff->getPort(id_D);
            if (!d)
                log_error("janus: flip-flop '%s' has no D\n", ctx->nameOf(ff));
            CellInfo *lut = d->driver.cell;
            if (lut && lut->type == id_JANUS_LUT3 && d->users.entries() == 1) {
                ff->disconnectPort(id_D);
                lut->disconnectPort(id_O);
                take_lut(lut, lc);
            } else {
                ff->movePortTo(id_D, lc, id_lc_in[0]);
                lc->params[id_INIT] = Property(0xaa, 8);
            }
            ff->movePortTo(id_E, lc, id_ce);
            ff->movePortTo(id_Q, lc, id_out);
            lc->params[id_OUTQ] = Property(1, 1);
            erase(ff);
        }
        for (CellInfo *lut : cells_of(id_JANUS_LUT3)) {
            CellInfo *lc = ctx->createCell(ctx->idf("%s$lc", lut->name.c_str(ctx)), id_LogicCell);
            lut->movePortTo(id_O, lc, id_out);
            take_lut(lut, lc);
            lc->params[id_OUTQ] = Property(0, 1);
        }
    }

    void take_lut(CellInfo *lut, CellInfo *lc)
    {
        for (int k = 0; k < K; k++)
            lut->movePortTo(id_lut_in[k], lc, id_lc_in[k]);
        lc->params[id_INIT] = Property(int_or_default(lut->params, id_INIT), 1 << K);
        erase(lut);
    }

    // Constants are never routed. LUT inputs fold into INIT, a pin whose mux offers the constant gets a CONST_<pin>
    // attr for the assembler, any other pin is driven by a constant LogicCell.
    void pack_constants()
    {
        std::vector<NetInfo *> nets;
        for (auto &net : ctx->nets) {
            CellInfo *drv = net.second->driver.cell;
            if (drv && drv->type.in(id_VCC, id_GND))
                nets.push_back(net.second.get());
        }
        for (NetInfo *net : nets) {
            bool v = net->driver.cell->type == id_VCC;
            std::vector<PortRef> users;
            for (auto &usr : net->users)
                users.push_back(usr);
            for (auto &usr : users) {
                CellInfo *ci = usr.cell;
                ci->disconnectPort(usr.port);
                auto lut_in = std::find(id_lc_in.begin(), id_lc_in.end(), usr.port);
                auto offered = pin_consts.find({ci->type, usr.port});
                if (ci->type == id_LogicCell && lut_in != id_lc_in.end())
                    fold(ci, lut_in - id_lc_in.begin(), v);
                else if (offered != pin_consts.end() && offered->second.count(v))
                    ci->attrs[ctx->idf("CONST_%s", usr.port.c_str(ctx))] = Property(v, 1);
                else
                    ci->connectPort(usr.port, const_cell(v)->getPort(id_out));
            }
            CellInfo *drv = net->driver.cell;
            drv->disconnectPort(id_Y);
            erase(drv);
        }
    }

    // INIT with input k held at v, so it no longer depends on that input.
    void fold(CellInfo *lc, int k, bool v)
    {
        int init = int_or_default(lc->params, id_INIT), folded = 0;
        for (int i = 0; i < (1 << K); i++)
            if ((init >> ((i & ~(1 << k)) | (int(v) << k))) & 1)
                folded |= 1 << i;
        lc->params[id_INIT] = Property(folded, 1 << K);
    }

    CellInfo *const_cell(bool v)
    {
        CellInfo *&lc = const_cells[v];
        if (lc)
            return lc;
        lc = ctx->createCell(ctx->id(v ? "$janus$const1" : "$janus$const0"), id_LogicCell);
        lc->params[id_INIT] = Property(v ? 0xff : 0, 1 << K);
        lc->params[id_OUTQ] = Property(0, 1);
        lc->addOutput(id_out);
        lc->connectPort(id_out, ctx->createNet(ctx->id(v ? "$janus$const1_net" : "$janus$const0_net")));
        return lc;
    }

    // A pad or host cell takes its bel's arcs, a hard block the slowest of its type's. Every cell with a register
    // gets a `clock` port on the core's clock, a net without a driver, so neither the arch nor the router sees it.
    void pack_timing(NetInfo *clk)
    {
        if (!clk)
            clk = ctx->createNet(ctx->id("$janus$clock"));
        dict<IdString, Arcs> type_arcs;
        for (auto &cell : ctx->cells) {
            CellInfo *ci = cell.second.get();
            if (ci == const_cells[0] || ci == const_cells[1])
                continue;
            if (ci->type == id_LogicCell)
                add_timing(ci, logic_arcs[int_or_default(ci->params, id_OUTQ)], clk);
            else if (ci->attrs.count(id_BEL))
                add_timing(ci, bel_arcs[bels.at(ci->attrs.at(id_BEL).as_string())], clk);
            else {
                if (!type_arcs.count(ci->type))
                    type_arcs[ci->type] = slowest(ci->type);
                add_timing(ci, type_arcs.at(ci->type), clk);
            }
        }
    }

    // Every bel of the type must have the same arcs, so a hole on one does not go unnoticed.
    Arcs slowest(IdString type)
    {
        Arcs r;
        auto worst = [](auto &m, auto k, delay_t v) {
            auto it = m.find(k);
            if (it == m.end() || it->second < v)
                m[k] = v;
        };
        std::vector<BelId> of_type;
        for (auto &[n, bel] : bels) {
            if (ctx->getBelType(bel) != type)
                continue;
            of_type.push_back(bel);
            Arcs &a = bel_arcs[bel];
            for (auto &[p, v] : a.c)
                worst(r.c, p, v);
            for (auto &[p, v] : a.s)
                worst(r.s, p, v);
            for (auto &[p, v] : a.d)
                worst(r.d, p, v);
        }
        for (BelId bel : of_type) {
            Arcs &a = bel_arcs[bel];
            if (a.c.size() != r.c.size() || a.s.size() != r.s.size() || a.d.size() != r.d.size())
                log_error("janus: the delays file gives %s fewer arcs than other %s bels\n", ctx->nameOfBel(bel),
                          type.c_str(ctx));
        }
        return r;
    }

    // A Cnt4 compare output follows the block's inputs only in Step mode (2), else just the count.
    bool count_only_compare(const CellInfo *ci, IdString out) const
    {
        if (ci->type != ctx->id("Cnt4"))
            return false;
        for (int i = 0; i < 2; i++)
            if (out == ctx->idf("c%d", i))
                return int_or_default(ci->params, ctx->idf("cm%d", i)) != 2;
        return false;
    }

    void add_timing(CellInfo *ci, const Arcs &a, NetInfo *clk)
    {
        bool clocked = false;
        for (auto &[p, v] : a.c) {
            if (!ci->getPort(p))
                continue;
            ctx->addCellTimingClockToOut(ci->name, p, id_clock, v);
            clocked = true;
        }
        for (auto &[p, v] : a.s) {
            if (!ci->getPort(p))
                continue;
            ctx->addCellTimingSetupHold(ci->name, p, id_clock, v, 0);
            clocked = true;
        }
        for (auto &[pp, v] : a.d)
            if (ci->getPort(pp.first) && ci->getPort(pp.second) && !count_only_compare(ci, pp.second))
                ctx->addCellTimingDelay(ci->name, pp.first, pp.second, v);
        if (clocked) {
            ci->addInput(id_clock);
            ci->connectPort(id_clock, clk);
            // No bel pin, so router2 does not look for one either.
            ctx->clearCellBelPinMap(ci->name, id_clock);
            ctx->addCellTimingClock(ci->name, id_clock);
        }
        for (auto &[p, port] : ci->ports) {
            if (!port.net || p == id_clock || a.c.count(p) || a.s.count(p))
                continue;
            if (std::none_of(a.d.begin(), a.d.end(),
                             [&](auto &d) { return d.first.first == p || d.first.second == p; }))
                log_error("janus: the delays file has no arc for '%s' port '%s'\n", ctx->nameOf(ci), p.c_str(ctx));
        }
    }

    // "<tile>/<rest>" as a two element name, so the written names read back unchanged.
    IdStringList name(const std::string &s)
    {
        size_t p = s.find('/');
        if (p == std::string::npos)
            log_error("janus: name '%s' has no tile\n", s.c_str());
        std::array<IdString, 2> parts{ctx->id(s.substr(0, p)), ctx->id(s.substr(p + 1))};
        return IdStringList(parts);
    }

    WireId wire(const std::string &n) const
    {
        auto it = wires.find(n);
        if (it == wires.end())
            log_error("janus: unknown wire '%s'\n", n.c_str());
        return it->second;
    }

    void read_arch(const std::string &path)
    {
        std::ifstream in(path);
        if (!in)
            log_error("janus: cannot open %s\n", path.c_str());
        std::string line;
        if (!std::getline(in, line) || line != "# janus arch v1")
            log_error("janus: %s is not a janus arch v1 file\n", path.c_str());
        // An X record may name a link wire declared by a later tile.
        std::vector<std::pair<std::string, std::string>> pips;
        while (std::getline(in, line)) {
            if (line.empty() || line[0] == '#')
                continue;
            std::istringstream ss(line);
            std::string kind;
            ss >> kind;
            if (kind == "T") {
                int x, y;
                ss >> x >> y;
                width = std::max(width, x + 1);
                height = std::max(height, y + 1);
            } else if (kind == "W") {
                std::string n, role;
                int x, y;
                ss >> n >> x >> y >> role;
                WireId w = ctx->addWire(name(n), ctx->id(role), x, y);
                wires[n] = w;
                if (role == "const")
                    const_wires[w] = const_level(n);
            } else if (kind == "B") {
                std::string n, type;
                int x, y, z;
                ss >> n >> type >> x >> y >> z;
                bels[n] = ctx->addBel(name(n), ctx->id(type), Loc(x, y, z), false, false);
            } else if (kind == "P") {
                std::string bel, pin, dir, w;
                ss >> bel >> pin >> dir >> w;
                BelId b = bels.at(bel);
                ctx->addBelPin(b, ctx->id(pin), wire(w), dir == "I" ? PORT_IN : PORT_OUT);
                bel_pins[ctx->getBelType(b)].insert(ctx->id(pin));
            } else if (kind == "X") {
                std::string s, d;
                ss >> s >> d;
                pips.emplace_back(s, d);
            } else {
                log_error("janus: unknown record '%s'\n", line.c_str());
            }
        }
        if (args.count("delays"))
            read_delays(args.at("delays"));
        for (auto &[s, d] : pips)
            add_pip(wire(s), wire(d));
        if (!pip_delays.empty()) {
            auto &[s, d] = pip_delays.begin()->first;
            log_error("janus: the delays file has the pip %s -> %s, which is no routing pip\n", ctx->nameOfWire(s),
                      ctx->nameOfWire(d));
        }
        log_info("janus: %dx%d grid, %d wires, %d bels, %d pips\n", width, height, int(wires.size()),
                 int(bels.size()), int(pips.size()));
    }

    bool const_level(const std::string &n)
    {
        std::string local = n.substr(n.find('/') + 1);
        if (local != "const0" && local != "const1")
            log_error("janus: constant wire '%s' is neither const0 nor const1\n", n.c_str());
        return local == "const1";
    }

    // Constants are never routed: a pip out of one only records which constant the pin's mux offers.
    void add_pip(WireId src, WireId dst)
    {
        auto c = const_wires.find(src);
        if (c != const_wires.end()) {
            for (auto bp : ctx->getWireBelPins(dst))
                pin_consts[{ctx->getBelType(bp.bel), bp.pin}].insert(c->second);
            return;
        }
        IdString dst_type = ctx->getWireType(dst);
        bool swap = dst_type == ctx->id("swap");
        delay_t delay = swap ? 0 : dst_type == ctx->id("link") ? 0.1 : 0.05;
        if (timed)
            delay = swap ? swap_delay(src, dst) : take_pip_delay(src, dst);
        const auto &d = ctx->wire_info(dst);
        IdStringList pip_name = IdStringList::concat(ctx->getWireName(src), ctx->getWireName(dst));
        ctx->addPip(pip_name, swap ? id_SWAP : id_MUX, src, dst, delay, Loc(d.x, d.y, 0));
    }

    delay_t take_pip_delay(WireId src, WireId dst)
    {
        auto it = pip_delays.find({src, dst});
        if (it == pip_delays.end())
            log_error("janus: the delays file lacks the pip %s -> %s\n", ctx->nameOfWire(src), ctx->nameOfWire(dst));
        delay_t delay = it->second;
        pip_delays.erase(it);
        return delay;
    }

    // A swap pip from the pin wire `slot<z>.<pin>` carries that physical input's LUT delay above `lut_base`.
    delay_t swap_delay(WireId src, WireId dst)
    {
        BelId bel = ctx->getWireBelPins(dst).at(0).bel;
        std::string local = ctx->getWireName(src)[1].str(ctx);
        return lut_delay(bel, ctx->id(local.substr(local.find('.') + 1))) - lut_base;
    }

    delay_t lut_delay(BelId bel, IdString in)
    {
        auto &d = bel_arcs[bel].d;
        auto it = d.find({in, id_out});
        if (it == d.end())
            log_error("janus: the delays file lacks D %s %s out\n", ctx->nameOfBel(bel), in.c_str(ctx));
        return it->second;
    }

    template <typename M, typename K> delay_t arc(M &m, K k, BelId bel, const char *rec, const char *pin)
    {
        auto it = m.find(k);
        if (it == m.end())
            log_error("janus: the delays file lacks %s %s %s\n", rec, ctx->nameOfBel(bel), pin);
        return it->second;
    }

    // See the `janus delays v1` format of the Janus Scala build: `X <src> <dst> <ns>`, `C <bel> <out> <ns>`,
    // `S <bel> <in> <ns>`, `D <bel> <in> <out> <ns>`, names as in the arch file.
    void read_delays(const std::string &path)
    {
        std::ifstream in(path);
        if (!in)
            log_error("janus: cannot open %s\n", path.c_str());
        std::string line;
        if (!std::getline(in, line) || line != "# janus delays v1")
            log_error("janus: %s is not a janus delays v1 file\n", path.c_str());
        timed = true;
        while (std::getline(in, line)) {
            if (line.empty() || line[0] == '#')
                continue;
            std::istringstream ss(line);
            std::vector<std::string> t;
            for (std::string tok; ss >> tok;)
                t.push_back(tok);
            std::string kind = t.empty() ? "" : t[0];
            size_t arity = kind == "D" ? 5 : kind == "X" || kind == "C" || kind == "S" ? 4 : 0;
            char *end;
            delay_t ns = arity == t.size() ? std::strtod(t.back().c_str(), &end) : 0;
            if (arity != t.size() || *end || !std::isfinite(ns) || ns < 0)
                log_error("janus: malformed delays record '%s'\n", line.c_str());
            if (kind == "X") {
                if (!pip_delays.emplace(std::make_pair(wire(t[1]), wire(t[2])), ns).second)
                    log_error("janus: duplicate delays record '%s'\n", line.c_str());
                continue;
            }
            auto b = bels.find(t[1]);
            if (b == bels.end())
                log_error("janus: the delays record '%s' names the unknown bel '%s'\n", line.c_str(), t[1].c_str());
            Arcs &a = bel_arcs[b->second];
            IdString p = bel_pin(b->second, t[2], kind == "C" ? PORT_OUT : PORT_IN, line);
            bool fresh = kind == "C"   ? a.c.emplace(p, ns).second
                         : kind == "S" ? a.s.emplace(p, ns).second
                                       : a.d.emplace(std::make_pair(p, bel_pin(b->second, t[3], PORT_OUT, line)), ns)
                                                 .second;
            if (!fresh)
                log_error("janus: duplicate delays record '%s'\n", line.c_str());
        }
        delay_t link_sum = 0;
        int links = 0;
        for (auto &[pip, ns] : pip_delays)
            if (ctx->getWireType(pip.second) == ctx->id("link")) {
                link_sum += ns;
                links++;
            }
        if (!links)
            log_error("janus: the delays file has no pip into a link wire\n");
        tile_delay = link_sum / links;
        logic_timing();
    }

    IdString bel_pin(BelId bel, const std::string &pin, PortType dir, const std::string &line)
    {
        IdString p = ctx->id(pin);
        auto pins = ctx->getBelPins(bel);
        if (std::find(pins.begin(), pins.end(), p) == pins.end() || ctx->getBelPinType(bel, p) != dir)
            log_error("janus: the delays record '%s' names '%s', which is no %s pin of %s\n", line.c_str(),
                      pin.c_str(), dir == PORT_IN ? "input" : "output", ctx->nameOfBel(bel));
        return p;
    }

    // `logic_arcs` from the per bel arcs: the slowest over all LogicCell bels and physical inputs, the LUT input's
    // own share taken off by the swap pip.
    void logic_timing()
    {
        std::vector<BelId> lcs;
        for (auto &[n, bel] : bels)
            if (ctx->getBelType(bel) == id_LogicCell)
                lcs.push_back(bel);
        if (lcs.empty())
            return;
        lut_base = lut_delay(lcs[0], id_lc_in[0]);
        for (BelId bel : lcs)
            for (IdString in : id_lc_in)
                lut_base = std::min(lut_base, lut_delay(bel, in));
        delay_t setup = -1e9, ce = 0, clk_out = 0;
        for (BelId bel : lcs) {
            Arcs &a = bel_arcs[bel];
            for (IdString in : id_lc_in)
                setup = std::max(setup, arc(a.s, in, bel, "S", in.c_str(ctx)) - lut_delay(bel, in));
            ce = std::max(ce, arc(a.s, id_ce, bel, "S", "ce"));
            clk_out = std::max(clk_out, arc(a.c, id_out, bel, "C", "out"));
        }
        for (IdString in : id_lc_in) {
            logic_arcs[0].d[{in, id_out}] = lut_base;
            logic_arcs[1].s[in] = lut_base + setup;
        }
        logic_arcs[1].s[id_ce] = ce;
        logic_arcs[1].c[id_out] = clk_out;
    }
};

struct JanusArch : ViaductArch
{
    JanusArch() : ViaductArch("janus") {};
    std::unique_ptr<ViaductAPI> create(const dict<std::string, std::string> &args) override
    {
        return std::make_unique<JanusImpl>(args);
    }
} janusArch;
} // namespace

NEXTPNR_NAMESPACE_END
