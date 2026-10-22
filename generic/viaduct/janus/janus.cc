/*
 * janus: the viaduct uarch of the Janus C-slowed fabric.
 *
 * The routing graph comes from the `janus arch v1` file the Janus Scala build emits (janus.fabric.ArchFile),
 * passed as `--vopt arch=<file>`. The bitstream is assembled in Scala from nextpnr's `--write` JSON.
 */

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

    void pack() override
    {
        pack_clock();
        pack_io();
        pack_logic();
        pack_constants();
        for (auto &cell : ctx->cells)
            if (!cell.second->type.in(id_LogicCell, id_Gpio))
                log_error("janus: cell '%s' of type '%s' has no Janus bel\n", ctx->nameOf(cell.second.get()),
                          cell.second->type.c_str(ctx));
    }

  private:
    static constexpr int K = 3;
    dict<std::string, std::string> args;
    IdString id_ibuf, id_obuf;
    // JANUS_LUT3 inputs and the LogicCell inputs they become.
    std::vector<IdString> id_lut_in, id_lc_in;
    // In arch order, which is the Fabric's pad numbering.
    std::vector<std::string> gpio_bels;
    CellInfo *const_cells[2] = {nullptr, nullptr};
    int width = 0, height = 0;
    dict<std::string, WireId> wires;
    dict<std::string, BelId> bels;
    // Constant wires and the level each holds.
    dict<WireId, bool> const_wires;
    // Per bel type and input pin, the constants its mux offers.
    dict<std::pair<IdString, IdString>, std::set<bool>> pin_consts;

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

    // The fabric clock is implicit: the one net clocking every flip-flop must be a top input, which is dropped.
    void pack_clock()
    {
        NetInfo *clk = nullptr;
        for (CellInfo *ff : cells_of(id_JANUS_DFFE)) {
            NetInfo *c = ff->getPort(id_C);
            if (!c)
                log_error("janus: flip-flop '%s' has no clock\n", ctx->nameOf(ff));
            if (clk && c != clk)
                log_error("janus: flip-flops on clocks '%s' and '%s', the fabric has one\n", ctx->nameOf(clk),
                          ctx->nameOf(c));
            clk = c;
        }
        if (!clk)
            return;
        CellInfo *drv = clk->driver.cell;
        if (!drv || drv->type != id_ibuf)
            log_error("janus: clock '%s' is not a top-level input\n", ctx->nameOf(clk));
        for (auto &usr : clk->users)
            if (usr.cell->type != id_JANUS_DFFE || usr.port != id_C)
                log_error("janus: clock '%s' also drives %s.%s\n", ctx->nameOf(clk), ctx->nameOf(usr.cell),
                          usr.port.c_str(ctx));
        for (CellInfo *ff : cells_of(id_JANUS_DFFE))
            ff->disconnectPort(id_C);
        drv->disconnectPort(id_O);
        erase(drv);
    }

    // nextpnr's top-port buffers become Gpios: `in` from the pad, `out` and `oe` towards it.
    void pack_io()
    {
        std::vector<CellInfo *> bufs;
        for (IdString type : {id_ibuf, id_obuf})
            for (CellInfo *ci : cells_of(type))
                bufs.push_back(ci);
        for (CellInfo *ci : bufs) {
            bool input = ci->type == id_ibuf;
            ci->type = id_Gpio;
            ci->renamePort(id_O, id_in);
            ci->renamePort(id_I, id_out);
            ci->addInput(id_oe);
            ci->connectPort(id_oe, const_net(!input));
            place_pad(ci);
        }
    }

    // `(* PAD = n *)` on a top port puts it on logical pad n, and bit i of a bus on pad n + i.
    void place_pad(CellInfo *ci)
    {
        if (!ci->attrs.count(id_PAD))
            return;
        int n = int_or_default(ci->attrs, id_PAD);
        std::string port = ci->name.str(ctx);
        if (port.back() == ']')
            n += std::stoi(port.substr(port.rfind('[') + 1));
        if (n < 0 || n >= int(gpio_bels.size()))
            log_error("janus: port '%s' is on pad %d, the fabric has %d\n", port.c_str(), n, int(gpio_bels.size()));
        ci->attrs[id_BEL] = gpio_bels.at(n);
    }

    // A net driven by a VCC/GND cell, which pack_constants resolves.
    NetInfo *const_net(bool v)
    {
        IdString n = ctx->id(v ? "$janus$vcc" : "$janus$gnd");
        if (ctx->nets.count(n))
            return ctx->nets.at(n).get();
        NetInfo *net = ctx->createNet(n);
        CellInfo *drv = ctx->createCell(ctx->id(v ? "$janus$vcc_drv" : "$janus$gnd_drv"), v ? id_VCC : id_GND);
        drv->addOutput(id_Y);
        drv->connectPort(id_Y, net);
        return net;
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
                if (type == "Gpio")
                    gpio_bels.push_back(n);
            } else if (kind == "P") {
                std::string bel, pin, dir, w;
                ss >> bel >> pin >> dir >> w;
                ctx->addBelPin(bels.at(bel), ctx->id(pin), wire(w), dir == "I" ? PORT_IN : PORT_OUT);
            } else if (kind == "X") {
                std::string s, d;
                ss >> s >> d;
                pips.emplace_back(s, d);
            } else {
                log_error("janus: unknown record '%s'\n", line.c_str());
            }
        }
        for (auto &[s, d] : pips)
            add_pip(wire(s), wire(d));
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
        const auto &d = ctx->wire_info(dst);
        IdStringList pip_name = IdStringList::concat(ctx->getWireName(src), ctx->getWireName(dst));
        ctx->addPip(pip_name, swap ? id_SWAP : id_MUX, src, dst, delay, Loc(d.x, d.y, 0));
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
