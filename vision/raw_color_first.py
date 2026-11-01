"""待取颜色协议及每次请求独立的顶面候选搜索。"""

from material_circle_fast import target_circles

# 保留旧配置名称供兼容；正式识别链路已移除无目标中心抓取。
RAW_CENTER_FALLBACK_ENABLED = 0
# 每次原料抓取请求最多等待20秒，超时返回错误，不输出目标坐标。
RAW_CENTER_FALLBACK_SECONDS = 20.0


def pending_colours(command):
    if (
        len(command) != 3
        or not command.startswith("&")
        or any(c not in "0123456789abcdefABCDEF" for c in command[1:])
    ):
        raise ValueError("RAW MASK INVALID")
    try:
        mask = int(command[1:], 16)
    except ValueError:
        raise ValueError("RAW MASK INVALID")
    if not 1 <= mask <= 63:
        raise ValueError("RAW MASK INVALID")
    return tuple(str(c) for c in range(1, 7) if mask & (1 << (c - 1)))


def pending_circles(
    frame,
    colours,
    detector,
    mask_fn,
    radius,
    previous,
    tracked_colour,
    missed,
    search_state=None,
):
    kwargs = dict(allow_black="5" in colours, hough_param2=15, target_color=colours)
    black_only = tuple(colours) == ("5",)
    # 黑色发现与全幅恢复都须验证同样的物块边沿。
    full_kwargs = kwargs
    # 该颜色在确认完成前保持全幅恢复。
    # 搜索状态只属于本次请求，丢失跟踪或更换颜色后释放。
    if search_state is not None:
        if (
            previous is None
            or missed >= 2
            or tracked_colour not in colours
            or tracked_colour not in search_state.get("full_colours", ())
        ):
            search_state.clear()
        if search_state.get("full_colours"):
            rows = detector(frame, radius, **full_kwargs)
            return [row for row in rows if str(row["color"]) in colours]
    # 裁剪会改变弱边缘种子；同帧恢复全图，避免全图成功、局部失败反复交替而无法连续确认。

    if previous is not None and tracked_colour in colours and missed < 2:
        rows = target_circles(
            frame, tracked_colour, detector, mask_fn, radius, previous
        )
        if not rows or (
            tracked_colour == "5"
            and not any(
                (row["u"] - previous[0]) ** 2 + (row["v"] - previous[1]) ** 2 <= 3**2
                for row in rows
            )
        ):
            rows = detector(frame, radius, **full_kwargs)
            if rows and search_state is not None:
                search_state["full_colours"] = tuple(str(row["color"]) for row in rows)
    else:
        if missed:
            rows = detector(frame, radius, **full_kwargs)
        else:
            # 清晰顶面使用快速搜索；弱候选转入本次请求的物块边沿确认。

            rows = detector(frame, radius, fast_search=True, **kwargs)
            rows = [row for row in rows if str(row["color"]) in colours]
            if not rows:
                rows = detector(frame, radius, **full_kwargs)
    if (
        black_only
        and search_state is not None
        and any(row.get("support", 1) < 0.85 for row in rows)
    ):
        # 弱顶面裁剪会改变边沿种子，连续确认直接用同一全幅路径，避免第二帧先做失败裁剪。

        search_state["full_colours"] = ("5",)
    return [row for row in rows if str(row["color"]) in colours]
