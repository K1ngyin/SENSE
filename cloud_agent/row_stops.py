"""Map-specific aisle locations supplied by the navigation team for operator preview."""

import re


SIDES = {"左": "left", "右": "right", "中": "center"}
NUMERALS = "零一二三四五六七八九"
ROW_NUMBER = re.compile(r"第\s*([0-9]{1,3}|[零一二两三四五六七八九十]{1,3})\s*排")


def parse_waypoints(body):
    if not isinstance(body, dict) or set(body) != {"map_version", "frame_id", "stops"}:
        raise ValueError("停靠点文件需要 map_version、frame_id 和 stops。")
    version, stops = body["map_version"], body["stops"]
    if not isinstance(version, str) or not 1 <= len(version) <= 128 or body["frame_id"] != "map":
        raise ValueError("请提供有效的地图版本和 map 坐标系。")
    if not isinstance(stops, list) or len(stops) > 1000:
        raise ValueError("stops 须为最多 1000 个停靠点的列表。")
    result, ids = [], set()
    for stop in stops:
        if not isinstance(stop, dict) or set(stop) != {"stop_id", "label", "row", "side", "x", "y", "yaw"}:
            raise ValueError("每个停靠点需包含 stop_id、label、row、side、x、y 和 yaw。")
        for key in ("stop_id", "label"):
            value = stop[key]
            if not isinstance(value, str) or value.strip() != value or not 1 <= len(value) <= 128 or not value.isprintable():
                raise ValueError("停靠点编号和名称须为非空短文本。")
        if stop["stop_id"] in ids:
            raise ValueError("同一地图内的停靠点编号须唯一。")
        if type(stop["row"]) is not int or not 1 <= stop["row"] <= 999 or stop["side"] not in tuple(SIDES.values()):
            raise ValueError("row 须为正整数；side 可取 left、right 或 center。")
        for key in ("x", "y", "yaw"):
            val = stop[key]
            if type(val) not in (int, float) or not -1e15 <= val <= 1e15:
                raise ValueError("位置和朝向须为有限的米数或弧度。")
        result.append(dict(stop))
        ids.add(stop["stop_id"])
    return {"map_version": version, "frame_id": "map", "stops": result}


def requested_row(text):
    match = ROW_NUMBER.search(text)
    if not match:
        return None
    number = match[1].replace("两", "二")
    if number.isdecimal():
        return int(number)
    if len(number) == 1 and number in NUMERALS:
        return NUMERALS.index(number)
    tens = re.fullmatch(r"([一二三四五六七八九])?十([一二三四五六七八九])?", number)
    if tens:
        return 10 * NUMERALS.index(tens[1] or "一") + NUMERALS.index(tens[2] or "零")
    return None


def preview(receipt, registry):
    text = receipt["instruction"]
    row = requested_row(text)
    if row is None or re.search(r"取消|停止|急停|不要|别去", text):
        return receipt
    if receipt["data"].get("source") != "map" or receipt["status"] not in {"NAVIGATION_UNAVAILABLE", "NEEDS_CLARIFICATION"}:
        return receipt
    side = next((value for key, value in SIDES.items() if key in text), None)
    matches = [s for s in registry["stops"] if s["row"] == row and (not side or s["side"] == side)]
    receipt["data"].update(stops=matches, row=row)
    receipt["trace"].append({"tool": "query_row_stops", "arguments": {"row": row, "side": side}, "status": "SUCCESS"})
    if matches:
        receipt["message"] = f"第 {row} 排有 {len(matches)} 个已标注的候选停靠点，可在地图预览。实车导航待接入。"
        receipt["status"] = "PREVIEW_ONLY"
    else:
        receipt.update(status="NOT_FOUND", message=f"这次地图的停靠点清单中没有符合条件的第 {row} 排标注。")
    return receipt
