import pcbnew
import wx


# Convert millimeters to KiCad internal unit (IU)
def mm(x: float) -> int:
    return pcbnew.FromMM(x)

# Show a message dialog
def info(msg: str, title="TP → OUT AutoWire"):
    wx.MessageBox(str(msg), str(title))

# Read board default clearance, fallback to 0.127mm if unavailable.
# d = clearance
# Δ = width + clearance
def get_clearance_iu(board) -> int:
    """
    Return clearance in internal units (IU), compatible across KiCad versions.
    Fallback to 0.127mm if API differs.
    """
    ds = board.GetDesignSettings()

    # KiCad 9 python bindings often provide DefaultNetClass()
    try:
        nc = ds.DefaultNetClass()
        return int(nc.GetClearance())
    except Exception:
        pass

    # Older/alternate bindings
    try:
        nc = ds.GetDefaultNetClass()
        return int(nc.GetClearance())
    except Exception:
        pass

    # Netclasses access (varies)
    try:
        ncs = board.GetNetClasses()
        try:
            nc = ncs.GetDefault()
            return int(nc.GetClearance())
        except Exception:
            pass
        try:
            nc = ncs.GetNetClass("Default")
            return int(nc.GetClearance())
        except Exception:
            pass
    except Exception:
        pass

    return mm(0.127)

# Get footprint name
def footprint_name(fp) -> str:
    try:
        return str(fp.GetFPID().GetLibItemName())
    except Exception:
        try:
            return str(fp.GetFPIDAsString())
        except Exception:
            return ""

# Find footprint by reference, e.g. ref="OUT"
def get_ref_footprint(board, ref: str):
    for fp in board.GetFootprints():
        if str(fp.GetReference()) == ref:
            return fp
    return None

# Get pads of a footprint, sorted by pad name
def get_sorted_pads(fp):
    pads = list(fp.Pads())

    def key(p):
        name = str(p.GetPadName())
        try:
            return int(name)
        except Exception:
            return 999999

    pads.sort(key=key)
    return pads


def find_testpoints(board, name_substr: str):
    """
    Find footprints whose footprint name contains name_substr.
    """
    out = []
    for fp in board.GetFootprints():
        if name_substr in footprint_name(fp):
            out.append(fp)
    return out

# Ensure a net exists. If already exists → return it. Otherwise create and return.
def ensure_net(board, name: str) -> pcbnew.NETINFO_ITEM:
    net = board.FindNet(name)
    if net:
        return net
    net = pcbnew.NETINFO_ITEM(board, name)
    board.Add(net)
    return net


def add_track(board, p0, p1, layer, width, net):
    t = pcbnew.PCB_TRACK(board)
    t.SetStart(p0)
    t.SetEnd(p1)
    t.SetLayer(layer)
    t.SetWidth(width)
    t.SetNet(net)
    board.Add(t)

# Determine if a layer id is a copper layer
def is_copper_layer(board, lid: int) -> bool:
    try:
        return pcbnew.IsCopperLayer(lid)
    except Exception:
        return "Cu" in str(board.GetLayerName(lid))

# Use layer of selected item if possible, otherwise popup dialog
def get_layer_from_selection(board):
    """
    If user selected any item that has GetLayer(), use that layer.
    """
    try:
        sel = pcbnew.GetCurrentSelection()
        if sel:
            for it in sel:
                if hasattr(it, "GetLayer"):
                    lid = int(it.GetLayer())
                    if is_copper_layer(board, lid):
                        return lid
    except Exception:
        pass
    return None

# Popup dialog to choose a copper layer
def choose_copper_layer_dialog(board):
    """
    Popup dialog to choose a copper layer.
    """
    layers = []
    for lid in range(pcbnew.PCB_LAYER_ID_COUNT):
        try:
            name = board.GetLayerName(lid)
        except Exception:
            continue
        if name and is_copper_layer(board, lid):
            layers.append((lid, str(name)))

    if not layers:
        return None

    choices = [name for _, name in layers]
    dlg = wx.SingleChoiceDialog(
        None,
        "Choose routing layer for TP → OUT:",
        "TP → OUT AutoWire",
        choices
    )
    try:
        if dlg.ShowModal() != wx.ID_OK:
            return None
        idx = dlg.GetSelection()
        return layers[idx][0]
    finally:
        dlg.Destroy()

# Group testpoints into “rows” based on pitch
def cluster_rows_by_pitch(tp_list, pitch_mm: float):
    pitch = mm(pitch_mm)
    pts = []
    for fp in tp_list:
        pads = list(fp.Pads())
        p = pads[0].GetPosition() if pads else fp.GetPosition()
        pts.append((fp, int(p.y), int(p.x)))

    pts.sort(key=lambda t: t[1])  # by y

    rows = []
    for fp, y, x in pts:
        placed = False
        for r in rows:
            if abs(y - r["y_ref"]) <= pitch // 2:
                r["items"].append((fp, y, x))
                r["y_ref"] = int(sum(i[1] for i in r["items"]) / len(r["items"]))
                placed = True
                break
        if not placed:
            rows.append({"y_ref": y, "items": [(fp, y, x)]})

    out_rows = []
    for r in rows:
        r["items"].sort(key=lambda t: t[2])  # by x
        out_rows.append([fp for fp, _, _ in r["items"]])

    return out_rows


class TPtoOUT(pcbnew.ActionPlugin):
    def defaults(self):
        self.name = "TP → OUT"
        self.category = "CoilTools"
        self.description = "Route TestPoints to OUT header using OUT_PAD_MAP; choose routing layer via dialog."

    def Run(self):
        board = pcbnew.GetBoard()
        if not board:
            return

        # ========== Configurable Parameters ==========
        OUT_REF = "OUT"
        TP_FOOTPRINT_SUBSTR = "TestPoint_THTPad"
        COIL_PITCH_MM = 49.53
        TRACE_W_MM = 0.1270

        # Horizontal approach offset: decreases per row (max 8mm)
        X_APPROACH_MAX_MM = 8.0
        X_APPROACH_MIN_MM = 0.6

        OUT_PAD_MAP = {
            "F.Cu": [1, 4, 7, 14, 17, 20, 27, 30, 33],
            "In1.Cu": [2, 5, 15, 18, 28, 31],
            "In2.Cu": [3, 6, 16, 19, 29, 32],
            "In3.Cu": [8, 9, 10, 21, 22, 23],
            "In4.Cu": [11, 12, 13, 24, 25, 26],
        }
        # ============================================

        # Find OUT header
        out_fp = get_ref_footprint(board, OUT_REF)
        if not out_fp:
            info(f"Cannot find OUT header: ref='{OUT_REF}'")
            return

        out_pads = get_sorted_pads(out_fp)
        if not out_pads:
            info("OUT header has no pads.")
            return

        # Find TestPoints
        tps = find_testpoints(board, TP_FOOTPRINT_SUBSTR)
        if not tps:
            info(f"No TestPoint footprints found with name containing '{TP_FOOTPRINT_SUBSTR}'")
            return

        # Determine routing layer: prefer selected, else show dialog
        layer = get_layer_from_selection(board)
        if layer is None:
            layer = choose_copper_layer_dialog(board)
        if layer is None:
            return

        layer_name = str(board.GetLayerName(layer))
        if layer_name not in OUT_PAD_MAP:
            info(f"No OUT_PAD_MAP entry for layer '{layer_name}'.\nPlease add it into OUT_PAD_MAP.")
            return
        pad_map = OUT_PAD_MAP[layer_name]

        # Cluster TP into rows (y-major), in-row sorted by x
        rows = cluster_rows_by_pitch(tps, COIL_PITCH_MM)
        if not rows:
            info("Row clustering returned empty rows.")
            return

        width = mm(TRACE_W_MM)
        clearance = get_clearance_iu(board)
        d = clearance
        delta = width + clearance

        # Automatically determine whether OUT is left or right of TP
        tp_xs = []
        for fp in tps:
            pads = list(fp.Pads())
            p = pads[0].GetPosition() if pads else fp.GetPosition()
            tp_xs.append(int(p.x))
        tp_x_avg = sum(tp_xs) / max(1, len(tp_xs))

        out_xs = [int(p.GetPosition().x) for p in out_pads]
        out_x_avg = sum(out_xs) / max(1, len(out_xs))

        # TP is right of OUT → positive offset, else negative
        x_sign = 1 if tp_x_avg >= out_x_avg else -1

        # Row-based decreasing offset
        total_rows = len(rows)
        X_MAX = mm(X_APPROACH_MAX_MM)  # 8.0 mm
        X_MIN = mm(X_APPROACH_MIN_MM)  # 0.6 mm

        def row_x_offset(row_idx: int) -> int:
            if total_rows <= 1:
                return int(X_MIN)
            frac = row_idx / (total_rows - 1)  # 0 → 1
            return int(round(X_MAX - (X_MAX - X_MIN) * frac))

        idx = 0  # k-th connection on this layer (used for pad_map & net name)

        for row_idx, row in enumerate(rows):
            n_in_row = len(row)
            if n_in_row == 0:
                continue

            # Bottom y of this row = max y of pads
            row_ys = []
            for fp in row:
                pads = list(fp.Pads())
                p = pads[0].GetPosition() if pads else fp.GetPosition()
                row_ys.append(int(p.y))
            y_bottom = max(row_ys) if row_ys else 0

            # Per-row decreasing horizontal offset
            X_APPROACH_OFFSET = row_x_offset(row_idx)

            for k, tp_fp in enumerate(row):  # row already sorted by x
                if idx >= len(pad_map):
                    info(f"OUT_PAD_MAP[{layer_name}] length is not enough.\nNeed at least {idx + 1} entries.")
                    return

                pad_num = int(pad_map[idx])  # 1-based
                pad_idx = pad_num - 1        # 0-based
                if pad_idx < 0 or pad_idx >= len(out_pads):
                    info(f"OUT pad number {pad_num} is out of range (OUT has {len(out_pads)} pads).")
                    return

                tp_pads = list(tp_fp.Pads())
                if not tp_pads:
                    idx += 1
                    continue

                tp_pad = tp_pads[0]
                tp_pos = tp_pad.GetPosition()

                out_pad = out_pads[pad_idx]
                out_pos = out_pad.GetPosition()

                # Each connection = dedicated net
                net = ensure_net(board, f"{layer_name}_TP_{idx}_OUT")
                tp_pad.SetNet(net)
                out_pad.SetNet(net)

                # Vertical channel within row
                y_channel = y_bottom + d + k * delta

                # Row 0: direct order
                # Other rows: reversed
                reverse = (row_idx > 0)

                # Special case: In4.Cu → even row0 reversed (improves pattern)
                if layer_name == "In4.Cu" and row_idx == 0:
                    reverse = True

                k_use = (n_in_row - 1 - k) if reverse else k

                # Approach x offset
                x_approach = int(out_pos.x) + x_sign * int(X_APPROACH_OFFSET) + int(k_use) * int(delta)

                # Routing: TP → down → horizontal → align to OUT → OUT
                p0 = tp_pos
                p1 = pcbnew.VECTOR2I(int(p0.x), int(y_channel))
                p2 = pcbnew.VECTOR2I(int(x_approach), int(y_channel))
                p3 = pcbnew.VECTOR2I(int(x_approach), int(out_pos.y))
                p4 = out_pos

                add_track(board, p0, p1, layer, width, net)
                add_track(board, p1, p2, layer, width, net)
                add_track(board, p2, p3, layer, width, net)
                add_track(board, p3, p4, layer, width, net)

                idx += 1

        pcbnew.Refresh()
        info("Done.")


TPtoOUT().register()
