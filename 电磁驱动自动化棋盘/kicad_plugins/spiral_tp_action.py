import math
import pcbnew
import wx


def mm(x: float) -> int:
    """Convert mm to KiCad internal units"""
    return pcbnew.FromMM(x)


def _get_enum(module_or_enum, names):
    """Return first existing attribute from names list, else None."""
    for n in names:
        if hasattr(module_or_enum, n):
            return getattr(module_or_enum, n)
    return None


def set_pad_through_hole(pad_obj):
    """KiCad 8/9 compatibility: Set pad attribute to Through-Hole"""
    # 1) Legacy naming (some versions at pcbnew top-level)
    v = _get_enum(pcbnew, ("PAD_ATTRIB_THROUGH_HOLE", "PAD_ATTRIB_PTH", "PAD_ATTRIB_TH"))
    if v is not None:
        pad_obj.SetAttribute(v)
        return

    # 2) New naming (some versions in pcbnew.PAD_ATTRIB enum)
    if hasattr(pcbnew, "PAD_ATTRIB"):
        v = _get_enum(pcbnew.PAD_ATTRIB, ("THROUGH_HOLE", "PTH", "TH"))
        if v is not None:
            pad_obj.SetAttribute(v)
            return

    # 3) Fallback: don't force setting (KiCad default is usually THT)
    return


def set_pad_shape_circle(pad_obj):
    """KiCad 8/9 compatibility: Set pad shape to circle"""
    v = _get_enum(pcbnew, ("PAD_SHAPE_CIRCLE", "PAD_SHAPE_ROUND"))
    if v is not None:
        pad_obj.SetShape(v)
        return

    if hasattr(pcbnew, "PAD_SHAPE"):
        v = _get_enum(pcbnew.PAD_SHAPE, ("CIRCLE", "ROUND"))
        if v is not None:
            pad_obj.SetShape(v)
            return

    return


def set_pad_layers_tht_cu_mask(pad_obj, board):
    """
    Set layer set: *.Cu + *.Mask (commonly used for THT testpoints)
    Use explicit layer addition to avoid version differences in LSET helpers.
    """
    lset = pcbnew.LSET()

    # Add all Cu layers
    try:
        layer_count = pcbnew.PCB_LAYER_ID_COUNT
    except Exception:
        layer_count = 64  # fallback

    for lid in range(layer_count):
        try:
            name = board.GetLayerName(lid)
            if name and name.endswith(".Cu"):
                lset.AddLayer(lid)
        except Exception:
            pass

    # Add mask layers
    for lname in ("F.Mask", "B.Mask"):
        try:
            lset.AddLayer(board.GetLayerID(lname))
        except Exception:
            pass

    pad_obj.SetLayerSet(lset)


def get_cursor_position_fallback():
    """Get cursor position with version compatibility fallback"""
    if hasattr(pcbnew, "GetCursorPosition"):
        try:
            return pcbnew.GetCursorPosition()
        except Exception:
            pass

    if hasattr(pcbnew, "GetCrossHairPosition"):
        try:
            return pcbnew.GetCrossHairPosition()
        except Exception:
            pass

    return pcbnew.VECTOR2I(0, 0)


def make_footprint(board):
    """Create footprint with compatibility fallback"""
    try:
        return pcbnew.FOOTPRINT(board)
    except Exception:
        fp = pcbnew.FOOTPRINT()
        try:
            fp.SetParent(board)
        except Exception:
            pass
        return fp


def set_pad_position_best_effort(pad_obj, pos):
    """Set pad position using available methods for compatibility"""
    try:
        pad_obj.SetPosition(pos)
    except Exception:
        pass
    if hasattr(pad_obj, "SetPos0"):
        try:
            pad_obj.SetPos0(pos)
        except Exception:
            pass
    if hasattr(pad_obj, "SetStart"):
        try:
            pad_obj.SetStart(pos)
        except Exception:
            pass


class SpiralWithTestPointPlugin(pcbnew.ActionPlugin):
    def defaults(self):
        self.name = "Spiral + End TestPoint (No Net)"
        self.category = "Coils"
        self.description = "Generate an octagonal-approx spiral on F.Cu, add a center via and an end THT testpoint pad (no net)."
        self.show_toolbar_button = True

    def Run(self):
        board = pcbnew.GetBoard()

        # ========= Default parameters =========
        spires_default = 100
        seg_default = 8                  # Segments per turn: 8 -> octagon approximation
        track_w_default = 0.127          # Trace width mm
        spacing_default = 0.127          # Trace spacing mm

        center_via_size = 0.25           # Via outer diameter mm
        center_via_drill = 0.15          # Via drill mm

        tp_pad_diameter = 1.0            # TestPoint pad diameter mm
        tp_pad_drill = 0.5               # TestPoint drill mm

        # Rotation for "flat edges" orientation
        rot = math.pi / 8                # 22.5°
        desired_final_angle = 3 * rot

        # ========= Input dialog =========
        dlg = wx.TextEntryDialog(
            None,
            "Input: spires,track_width(mm),spacing(mm)\nExample: 100,0.127,0.127",
            "Spiral Parameters",
            f"{spires_default},{track_w_default},{spacing_default}"
        )
        if dlg.ShowModal() != wx.ID_OK:
            dlg.Destroy()
            return
        raw = dlg.GetValue().strip()
        dlg.Destroy()

        try:
            parts = [p.strip() for p in raw.split(",")]
            spires = int(parts[0])
            track_w = float(parts[1])
            spacing = float(parts[2])
        except Exception:
            wx.MessageBox("Format error. Use: spires,track_width,spacing  (e.g. 100,0.127,0.127)", "Error")
            return

        seg = seg_default
        pitch = track_w + spacing  # Pas = Largeur de ligne + Espacement

        # ========= Center point: cursor position =========
        center = get_cursor_position_fallback()

        # ========= Calculate spiral points =========
        angle_step = 2 * math.pi / seg  # Incrément angulaire par segment
        radius_step = pitch * angle_step / (2 * math.pi)  # Incrément de rayon par segment
        N = spires * seg  # Calcul du nombre total de segments

        # Angle offset for edge orientation + end direction compensation
        angle_offset = (desired_final_angle - N * angle_step) % (2 * math.pi)
        angle = angle_offset

        r = track_w / 2.0
        x0 = center.x + mm(r * math.cos(angle))
        y0 = center.y + mm(r * math.sin(angle))

        pts = [(x0, y0)]
        rr = r
        aa = angle
        for _ in range(N):
            aa += angle_step
            rr += radius_step
            x = center.x + mm(rr * math.cos(aa))
            y = center.y + mm(rr * math.sin(aa))
            pts.append((x, y))

        # ========= Add objects to board =========
        # KiCad 9: No need for PushUndo (auto-managed)

        # 1) Draw F.Cu spiral (no net)
        fcu = board.GetLayerID("F.Cu")
        width_iu = mm(track_w)

        for i in range(len(pts) - 1):
            t = pcbnew.PCB_TRACK(board)
            t.SetLayer(fcu)
            t.SetWidth(width_iu)
            t.SetStart(pcbnew.VECTOR2I(pts[i][0], pts[i][1]))
            t.SetEnd(pcbnew.VECTOR2I(pts[i + 1][0], pts[i + 1][1]))
            t.SetNetCode(0)  # No net
            board.Add(t)

        # 2) Center via (no net)
        v = pcbnew.PCB_VIA(board)
        v.SetPosition(center)
        v.SetWidth(mm(center_via_size))
        v.SetDrill(mm(center_via_drill))
        # Via type (compatibility)
        if hasattr(pcbnew, "VIATYPE_THROUGH"):
            v.SetViaType(pcbnew.VIATYPE_THROUGH)
        v.SetNetCode(0)
        board.Add(v)

        # 3) End TestPoint: single-pad footprint (no net)
        end_x, end_y = pts[-1]
        end_pos = pcbnew.VECTOR2I(end_x, end_y)

        fp = make_footprint(board)
        fp.SetReference("TP?")
        fp.SetValue("TestPoint_THTPad_D1.0mm_Drill0.5mm")
        fp.SetPosition(end_pos)

        pad = pcbnew.PAD(fp)

        # Pad naming (compatibility)
        try:
            pad.SetName("1")
        except Exception:
            pass
        if hasattr(pad, "SetPadName"):
            try:
                pad.SetPadName("1")
            except Exception:
                pass

        set_pad_shape_circle(pad)
        set_pad_through_hole(pad)

        # Dimensions/drill
        pad.SetDrillSize(pcbnew.VECTOR2I(mm(tp_pad_drill), mm(tp_pad_drill)))
        pad.SetSize(pcbnew.VECTOR2I(mm(tp_pad_diameter), mm(tp_pad_diameter)))

        # Position (ensure accurate placement)
        set_pad_position_best_effort(pad, end_pos)

        # Layer set: *.Cu + *.Mask
        set_pad_layers_tht_cu_mask(pad, board)

        # No net
        pad.SetNetCode(0)

        fp.Add(pad)
        board.Add(fp)

        pcbnew.Refresh()
        wx.MessageBox("Done: Spiral + center via + end THT testpoint (no net).", "OK")


SpiralWithTestPointPlugin().register()