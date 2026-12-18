import pcbnew
import wx


def mm(x: float) -> int:
    return pcbnew.FromMM(x)


def info(msg: str, title="Via → IN (7337337 v2)"):
    wx.MessageBox(str(msg), str(title))


def get_clearance_iu(board) -> int:
    ds = board.GetDesignSettings()
    try:
        nc = ds.DefaultNetClass()
        return int(nc.GetClearance())
    except Exception:
        pass
    try:
        nc = ds.GetDefaultNetClass()
        return int(nc.GetClearance())
    except Exception:
        pass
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


def get_ref_footprint(board, ref: str):
    for fp in board.GetFootprints():
        if str(fp.GetReference()) == ref:
            return fp
    return None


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


def get_center_vias_by_size(board, dia_mm, drill_mm, tol_mm):
    target_dia = mm(dia_mm)
    target_drill = mm(drill_mm)
    tol = mm(tol_mm)

    vias = []
    for it in board.GetTracks():
        if isinstance(it, pcbnew.PCB_VIA):
            try:
                w = int(it.GetWidth())
                d = int(it.GetDrill())
            except Exception:
                continue
            if abs(w - target_dia) <= tol and abs(d - target_drill) <= tol:
                vias.append(it)
    return vias


def split_into_n_rows_by_largest_y_gaps(vias, n_rows: int):
    """
    强制把 vias 分成 n_rows 行：
    - 按 y 排序
    - 找相邻 y 的最大 (n_rows-1) 个 gap 作为切分点
    - 每段是一个 row
    段内再按 x 从左到右排序
    """
    if len(vias) < n_rows:
        raise ValueError("vias less than n_rows")

    pts = [(v, int(v.GetPosition().y), int(v.GetPosition().x)) for v in vias]
    pts.sort(key=lambda t: t[1])  # by y

    # gaps between consecutive points
    gaps = []
    for i in range(len(pts) - 1):
        dy = pts[i + 1][1] - pts[i][1]
        gaps.append((dy, i))  # cut AFTER i

    # choose largest n_rows-1 cuts
    gaps.sort(key=lambda t: t[0], reverse=True)
    cut_indices = sorted([idx for _, idx in gaps[: n_rows - 1]])

    rows = []
    start = 0
    for cut_after in cut_indices:
        segment = pts[start: cut_after + 1]
        segment.sort(key=lambda t: t[2])  # by x
        rows.append([v for v, _, _ in segment])
        start = cut_after + 1

    segment = pts[start:]
    segment.sort(key=lambda t: t[2])
    rows.append([v for v, _, _ in segment])

    # rows are currently top->bottom by y because segments follow y order
    return rows


class ViaToIN(pcbnew.ActionPlugin):
    def defaults(self):
        self.name = "Via → IN "
        self.category = "CoilTools"
        self.description = "Route center vias to IN on B.Cu with row pattern 7337337 using y-gap splitting (no pitch)."

    def Run(self):
        board = pcbnew.GetBoard()
        if not board:
            return

        # ====== 你的固定条件 ======
        IN_REF = "IN"

        VIA_DIA_MM = 0.25
        VIA_DRILL_MM = 0.15
        VIA_TOL_MM = 0.03

        TRACE_W_MM = 0.4
        LAYER = pcbnew.B_Cu

        EXPECT_COUNTS = [7, 3, 3, 7, 3, 3, 7]  # 7337337
        START_FOR_7 = 8  # 7个行：8..2
        START_FOR_3 = 4  # 3个行：4..2

        X_APPROACH_OFFSET_MM = 0.6
        # ==========================

        in_fp = get_ref_footprint(board, IN_REF)
        if not in_fp:
            info(f"Cannot find IN header: ref='{IN_REF}'")
            return
        in_pads = get_sorted_pads(in_fp)

        vias_all = get_center_vias_by_size(board, VIA_DIA_MM, VIA_DRILL_MM, VIA_TOL_MM)
        if not vias_all:
            info("No center vias found by size filter (0.25/0.15).")
            return

        try:
            rows = split_into_n_rows_by_largest_y_gaps(vias_all, n_rows=7)
        except Exception as e:
            info(f"Failed to split rows:\n{e}")
            return

        detected_counts = [len(r) for r in rows]
        if detected_counts != EXPECT_COUNTS:
            info(
                "Row count mismatch.\n"
                f"Detected: {detected_counts}\n"
                f"Expected: {EXPECT_COUNTS}\n\n"
            )
            return

        width = mm(TRACE_W_MM)   #0.4mm
        clearance = get_clearance_iu(board)
        d = clearance
        delta = width + clearance
        x_off = mm(X_APPROACH_OFFSET_MM)   #0.6mm

        global_idx = 0  # IN 1..33

        for row_i, row in enumerate(rows):
            m = len(row)
            y_bottom = max(int(v.GetPosition().y) for v in row)
            y_top = min(int(v.GetPosition().y) for v in row)

            START = START_FOR_7 if m == 7 else START_FOR_3  # 7 or 3

            for k, via in enumerate(row):
                step = START - k
                if step < 1:
                    step = 1

                pad_num = global_idx + 1
                pad_idx = pad_num - 1
                if pad_idx >= len(in_pads):
                    info(f"IN pads not enough: need pad {pad_num}")
                    return

                in_pad = in_pads[pad_idx]
                in_pos = in_pad.GetPosition()
                via_pos = via.GetPosition()

                net = ensure_net(board, f"IN_{pad_num:02d}")
                via.SetNet(net)
                in_pad.SetNet(net)

                y_channel = int(y_bottom + d + step * delta)
                # y_bottom：当前行最下面过孔的y坐标
                # d：安全间距（clearance）
                # step：阶梯递减值（8..2 或 4..2）
                # delta：width + clearance（线宽+间距）
                y_channel_up = int(y_top - d - step * delta) # 改为向上绘制

                if row_i == 0:
                    x_approach = int(in_pos.x - x_off - k * delta)
                elif row_i in [1, 2, 3]:
                    # 计算偏移量以保证连接焊盘时各行走线不短路
                    x_off_num = sum(EXPECT_COUNTS[:row_i])  # 累加前面行的过孔数量
                    # 随序号升高而增大
                    x_approach = int(in_pos.x - x_off - (k + x_off_num) * delta)
                else:  # row_i in [4, 5, 6]
                    x_off_num = sum(EXPECT_COUNTS[row_i+1:])
                    # 随序号升高而减小：使用减法（原始逻辑）
                    x_approach = int(in_pos.x - x_off - (step + x_off_num) * delta)
                # in_pos.x：IN焊盘的x坐标（目标位置）
                # x_off：基础偏移量（0.6mm，转换为纳米）
                # step：阶梯值（8..2 或 4..2）
                # delta：width + clearance（线宽+安全间距）

                p0 = via_pos        # 过孔中心坐标
                p1 = pcbnew.VECTOR2I(p0.x, y_channel_up)   # 保持x不变，y增加到通道高度
                p2 = pcbnew.VECTOR2I(x_approach, y_channel_up)  # 保持y不变，x减少
                p3 = pcbnew.VECTOR2I(x_approach, in_pos.y)   # 保持x不变，y增加到IN焊盘高度
                p4 = in_pos         # IN焊盘中心坐标

                add_track(board, p0, p1, LAYER, width, net)
                add_track(board, p1, p2, LAYER, width, net)
                add_track(board, p2, p3, LAYER, width, net)
                add_track(board, p3, p4, LAYER, width, net)

                global_idx += 1

        pcbnew.Refresh()
        info("Done.")

ViaToIN().register()
