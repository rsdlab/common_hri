"""ISO 19143:2010を参考にしたCondition XML生成

types（検索対象）は1件以上、projection（取得対象）/selection（フィルター）/sorting（順番）は省略可能
"""
import math
from copy import deepcopy
from datetime import datetime
import xml.etree.ElementTree as ET

# 名前空間
FES_NS = "http://www.opengis.net/fes/2.0"
UNR_NS = "http://www.irc.atr.jp/std/unr/0.1"
GML_NS = "http://www.opengis.net/gml/3.2"
FW_NS = "urn:rsdlab:rtsi:condition:1"   # FW独自
for prefix, ns in (("fes", FES_NS), ("unr", UNR_NS), ("gml", GML_NS), ("fw", FW_NS)):
    ET.register_namespace(prefix, ns)


class ConditionError(ValueError):
    """不正な入力・未対応の条件"""


# 演算子の定義
COMPARISONS = {
    "PropertyIsEqualTo", "PropertyIsNotEqualTo", "PropertyIsGreaterThan",
    "PropertyIsGreaterThanOrEqualTo", "PropertyIsLessThan",
    "PropertyIsLessThanOrEqualTo",
}
LOGICAL = {"And", "Or", "Not"}
SPATIAL = {"Equals", "Disjoint", "Touches", "Within", "Overlaps", "Crosses",
           "Intersects", "Contains", "BBOX", "DWithin", "Beyond"}
TEMPORAL = {"After", "Before", "Begins", "BegunBy", "Ends", "EndedBy",
            "During", "TContains", "TEquals", "Meets", "MetBy",
            "TOverlaps", "OverlappedBy", "AnyInteracts"}


## ====XML生成用の補助関数====
# XMLの一要素を生成
def _element(ns, name, attrs=None, text=None):
    node = ET.Element(f"{{{ns}}}{name}", attrs or {})
    if text is not None:
        node.text = text
    return node


# <fes:Filter>生成用
def _fes(name, attrs=None, text=None):
    return _element(FES_NS, name, attrs, text)


# <fes:Literal>生成用
def _literal(value):
    if isinstance(value, bool):
        text = "true" if value else "false"
    elif isinstance(value, int):
        text = str(value)
    elif isinstance(value, float) and math.isfinite(value):
        text = str(value)
    elif isinstance(value, str):
        text = value
    else:
        raise ConditionError("Literalは文字列・整数・有限小数・真偽値に対応します")
    return _fes("Literal", text=text)


# <fes:ValueReference>生成用
def _reference(path):
    return _fes("ValueReference", text=_string(path, "property"))


# 必須項目があるか確認
def _keys(data, required=(), optional=()):
    if not isinstance(data, dict):
        raise ConditionError("辞書を指定してください")
    missing = set(required) - data.keys()
    unknown = data.keys() - set(required) - set(optional)
    if missing or unknown:
        raise ConditionError(f"不足項目: {missing}, 未対応項目: {unknown}")


# 空文字列の確認
def _string(value, field):
    if not isinstance(value, str) or not value.strip():
        raise ConditionError(f"{field}には空でない文字列が必要です")
    return value


# ---空間演算のための補助関数---
# 座標値の正当性確認
def _coords(value):
    if (not isinstance(value, (list, tuple)) or len(value) not in (2, 3)
            or any(isinstance(x, bool) or not isinstance(x, (int, float))
                   or not math.isfinite(x) for x in value)):
        raise ConditionError("座標は有限な2次元または3次元の数値列です")
    return " ".join(str(x) for x in value)

# 形状に応じたXML構造を生成
def _geometry(data):
    """GML Envelope / Pointのサブセット。座標変換は行わない。"""
    if not isinstance(data, dict):
        raise ConditionError("geometryは辞書です")
    kind = data.get("type")
    if kind == "Envelope":
        _keys(data, ("type", "lower", "upper", "srsName"))
        lower, upper = data["lower"], data["upper"]
        lo, hi = _coords(lower), _coords(upper)
        if len(lower) != len(upper) or any(a > b for a, b in zip(lower, upper)):
            raise ConditionError("Envelopeの座標範囲が不正です")
        node = _element(GML_NS, kind, {"srsName": _string(data["srsName"], "srsName")})
        node.append(_element(GML_NS, "lowerCorner", text=lo))
        node.append(_element(GML_NS, "upperCorner", text=hi))
    elif kind == "Point":
        _keys(data, ("type", "coordinates", "srsName", "id"))
        node = _element(GML_NS, kind, {"srsName": _string(data["srsName"], "srsName"),
                                     f"{{{GML_NS}}}id": _string(data["id"], "id")})
        node.append(_element(GML_NS, "pos", text=_coords(data["coordinates"])))
    else:
        raise ConditionError("geometryはEnvelopeまたはPointに対応します")
    return node


# 時間演算用のXMLを生成
def _time(data):
    if not isinstance(data, dict):
        raise ConditionError("timeは辞書です")
    kind = data.get("type")
    if kind == "TimeInstant":
        _keys(data, ("type", "id", "position"))
        parts = [("timePosition", data["position"])]
    elif kind == "TimePeriod":
        _keys(data, ("type", "id", "begin", "end"))
        parts = [("beginPosition", data["begin"]), ("endPosition", data["end"])]
    else:
        raise ConditionError("timeはTimeInstantまたはTimePeriodに対応します")
    node = _element(GML_NS, kind, {f"{{{GML_NS}}}id": _string(data["id"], "id")})
    instants = []
    for name, value in parts:
        _string(value, name)
        try:
            dt = datetime.fromisoformat(value.replace("Z", "+00:00"))
            if dt.tzinfo is None or dt.utcoffset() is None:
                raise ValueError()
        except ValueError as exc:
            raise ConditionError("時刻にはタイムゾーン付きISO 8601が必要です") from exc
        instants.append(dt)
        node.append(_element(GML_NS, name, text=value))
    if len(instants) == 2 and instants[0] > instants[1]:
        raise ConditionError("期間の開始が終了より後です")
    return node
## ====XML生成用の補助関数おわり====


## ====FES条件の生成====
# selectionの中身を生成
def _predicate(data, depth=0):
    if depth > 32:
        raise ConditionError("条件の入れ子が深すぎます")
    if not isinstance(data, dict):
        raise ConditionError("selectionは辞書です")
    
    # 演算子の取得
    op = _string(data.get("operator"), "operator")
    node = _fes(op)

    # 論理演算
    if op in LOGICAL:
        _keys(data, ("operator", "conditions"))
        children = data["conditions"]
        if not isinstance(children, list) or (len(children) != 1 if op == "Not" else len(children) < 2):
            raise ConditionError("Notは1条件、And/Orは2条件以上が必要です")
        for child in children:
            if isinstance(child, dict) and child.get("operator") == "ResourceId":
                raise ConditionError("ResourceIdはFilter直下に指定してください")
            node.append(_predicate(child, depth + 1))

    # 共通処理の比較演算
    elif op in COMPARISONS:
        _keys(data, ("operator", "property", "value"), ("matchCase", "matchAction"))
        if "matchCase" in data:
            if not isinstance(data["matchCase"], bool):
                raise ConditionError("matchCaseは真偽値です")
            node.set("matchCase", str(data["matchCase"]).lower())
        if "matchAction" in data:
            if data["matchAction"] not in ("All", "Any", "One"):
                raise ConditionError("matchActionはAll/Any/Oneです")
            node.set("matchAction", data["matchAction"])
        node.extend((_reference(data["property"]), _literal(data["value"])))

    # その他の比較演算
    elif op == "PropertyIsLike":
        _keys(data, ("operator", "property", "value"), ("wildCard", "singleChar", "escapeChar"))
        for key, default in (("wildCard", "*"), ("singleChar", "?"), ("escapeChar", "!")):
            char = data.get(key, default)
            if not isinstance(char, str) or len(char) != 1:
                raise ConditionError(f"{key}は1文字です")
            node.set(key, char)
        if len(set(node.attrib.values())) != 3:
            raise ConditionError("ワイルドカード等は異なる文字を指定してください")
        if not isinstance(data["value"], str):
            raise ConditionError("PropertyIsLikeのvalueは文字列です")
        node.extend((_reference(data["property"]), _literal(data["value"])))
    elif op in ("PropertyIsNull", "PropertyIsNil"):
        _keys(data, ("operator", "property"), ("nilReason",) if op == "PropertyIsNil" else ())
        if "nilReason" in data:
            node.set("nilReason", _string(data["nilReason"], "nilReason"))
        node.append(_reference(data["property"]))
    elif op == "PropertyIsBetween":
        _keys(data, ("operator", "property", "lower", "upper"))
        node.append(_reference(data["property"]))
        for name, key in (("LowerBoundary", "lower"), ("UpperBoundary", "upper")):
            boundary = _fes(name)
            boundary.append(_literal(data[key]))
            node.append(boundary)

    # 空間演算
    elif op == "Within" and "value" in data:
        # RoIS Annex F.2の場所名によるWithin（FES標準の幾何比較とは区別）
        _keys(data, ("operator", "property", "value"))
        node.extend((_reference(data["property"]), _literal(_string(data["value"], "value"))))
    elif op in SPATIAL:
        _keys(data, ("operator", "property", "geometry"),
              ("distance", "uom") if op in ("DWithin", "Beyond") else ())
        if op == "BBOX" and (not isinstance(data["geometry"], dict) or data["geometry"].get("type") != "Envelope"):
            raise ConditionError("BBOXにはEnvelopeが必要です")
        node.extend((_reference(data["property"]), _geometry(data["geometry"])))
        if op in ("DWithin", "Beyond"):
            distance = data.get("distance")
            if (isinstance(distance, bool) or not isinstance(distance, (int, float))
                    or not math.isfinite(distance) or distance < 0):
                raise ConditionError("distanceは0以上の有限数値です")
            node.append(_fes("Distance", {"uom": _string(data.get("uom"), "uom")}, str(distance)))

    # 時間演算
    elif op in TEMPORAL:
        _keys(data, ("operator", "property", "time"))
        node.extend((_reference(data["property"]), _time(data["time"])))

    # 識別子を直接指定
    elif op == "ResourceId":
        _keys(data, ("operator", "rid"))
        node.set("rid", _string(data["rid"], "rid"))
    else:
        raise ConditionError(f"未対応の演算: {op}")
    return node


# fes:Filterで囲む
def generate_filter(selection):
    """FES Filter要素を返す。条件なしはNone（空Filterを生成しない）"""
    if selection is None:
        return None
    node = _fes("Filter")
    if isinstance(selection, dict) and selection.get("operator") == "ResourceIds":
        _keys(selection, ("operator", "conditions"))
        children = selection["conditions"]
        if not isinstance(children, list) or not children:
            raise ConditionError("ResourceIdsには1件以上の条件が必要です")
        for child in children:
            if not isinstance(child, dict) or child.get("operator") != "ResourceId":
                raise ConditionError("ResourceIdsにはResourceIdのみ指定できます")
            node.append(_predicate(child))
    else:
        node.append(_predicate(selection))
    return node


# SortingのXMLを生成
def generate_sorting(sorting):
    if not isinstance(sorting, list):
        raise ConditionError("sortingはリストです")
    if not sorting:
        return None
    node = _fes("SortBy")
    for data in sorting:
        _keys(data, ("property",), ("order",))
        order = data.get("order", "ASC")
        if order not in ("ASC", "DESC"):
            raise ConditionError("orderはASC/DESCです")
        prop = _fes("SortProperty")
        prop.append(_reference(data["property"]))
        prop.append(_fes("SortOrder", text=order))
        node.append(prop)
    return node
## ====FES条件の生成終わり====


## ====RoISのCondition構造の生成====
# typeによる分類
RESULT_TYPES = {"ErrorDetail", "CommandResult", "QueryResult", "EventDetail"}
EVENT_TYPES = {"Event"}
COMPONENT_TYPES = {"Component", "EngineProfile"}


# typeの形式確認
def _validate_types(types):
    if not isinstance(types, list) or not types:
        raise ConditionError("typesは1件以上のリストです")
    for value in types:
        _string(value, "types")
        if any(char.isspace() for char in value):
            raise ConditionError("typesの各値に空白を含めないでください")
    if len(set(types)) != len(types):
        raise ConditionError("typesの重複は指定できません")


# Projection・Selection・SortingをXMLに追加
def _add_clauses(node, data, *, allow_projection=True, allow_sorting=True):
    projection = data.get("projection", [])
    if not isinstance(projection, list):
        raise ConditionError("projectionはリストです")
    if projection:
        if not allow_projection:
            raise ConditionError("この条件要素にはProjectionを指定できません")
        proj = _element(FW_NS, "Projection")
        seen = set()
        for path in projection:
            _string(path, "projection")
            if path in seen:
                raise ConditionError("Projection内の項目が重複しています")
            seen.add(path)
            proj.append(_element(FW_NS, "PropertyName", text=path))
        node.append(proj)
    filt = generate_filter(data.get("selection"))
    if filt is not None:
        node.append(filt)
    sorting = generate_sorting(data.get("sorting", []))
    if sorting is not None:
        if not allow_sorting:
            raise ConditionError("この条件要素にはSortingを指定できません")
        node.append(sorting)


# ComponentConditionの生成
def _component(data, index=1):
    _keys(data, (), ("id", "component_type", "mode", "projection", "selection", "sorting"))
    component_type = data.get("component_type", "")
    if not isinstance(component_type, str):
        raise ConditionError("component_typeは文字列です")
    mode = data.get("mode", "exclusive")
    if mode != "exclusive":
        raise ConditionError("現在はexclusiveのみ対応します")
    node = _element(UNR_NS, "ComponentCondition", {
        "id": _string(data.get("id", f"cond{index}"), "id"),
        "type": component_type,
        "mode": mode,
    })
    _add_clauses(node, data)
    return node


# ComponentGroupConditionの生成
def _group(data):
    # Annex Fのtypes/aliasesはグループ内の検索対象リソースとその別名。
    # EngineProfileなどは呼び出し側のgroup_dataで与える。
    group_types = data.get("group_types", [])
    aliases = data.get("aliases", [])
    for values, label in ((group_types, "group_types"), (aliases, "aliases")):
        if not isinstance(values, list):
            raise ConditionError(f"{label}はリストです")
        for value in values:
            _string(value, label)
            if any(c.isspace() for c in value):
                raise ConditionError(f"{label}に空白を含めないでください")
    if aliases and (len(group_types) != len(aliases) or len(set(aliases)) != len(aliases)):
        raise ConditionError("aliasesはgroup_typesと1対1に対応させてください")
    attrs = {}
    if group_types:
        attrs["types"] = " ".join(group_types)
    if aliases:
        attrs["aliases"] = " ".join(aliases)
    node = _element(UNR_NS, "ComponentGroupCondition", attrs)
    _add_clauses(node, data)
    components = data.get("components")
    if not isinstance(components, list) or not components:
        raise ConditionError("グループには1件以上のcomponentsが必要です")
    ids = set()
    for i, component in enumerate(components, 1):
        child = _component(component, i)
        if child.get("id") in ids:
            raise ConditionError("ComponentConditionのidが重複しています")
        ids.add(child.get("id"))
        node.append(child)
    return node


# Condition全体のXMLを生成
def _build_condition(condition):
    _keys(condition, ("types",), ("projection", "selection", "sorting", "kind",
                                  "component_type", "components", "group_types",
                                  "aliases", "id", "mode", "conditions"))
    types = condition["types"]
    _validate_types(types)
    kind = condition.get("kind")
    if kind is None:
        if set(types) <= COMPONENT_TYPES:
            kind = ("ComponentSet" if "conditions" in condition else
                    "ComponentGroupCondition" if "components" in condition else "ComponentCondition")
        elif set(types) <= RESULT_TYPES:
            kind = "ResultCondition"
        elif set(types) <= EVENT_TYPES:
            kind = "EventCondition"
        else:
            raise ConditionError("検索対象の種類が未定義です")
    body = {key: value for key, value in condition.items() if key not in ("types", "kind")}
    root = _element(UNR_NS, "SearchCondition")
    if kind == "ComponentSet":
        if len(types) != 1 or not set(types) <= COMPONENT_TYPES:
            raise ConditionError("ComponentSetに指定できないtypesです")
        _keys(body, ("conditions",))
        if not isinstance(body["conditions"], list) or not body["conditions"]:
            raise ConditionError("ComponentSetには1件以上の条件が必要です")
        for i, child in enumerate(body["conditions"], 1):
            if not isinstance(child, dict):
                raise ConditionError("子条件は辞書です")
            child = dict(child)
            child_kind = child.pop("kind", "ComponentCondition")
            if child_kind == "ComponentCondition":
                root.append(_component(child, i))
            elif child_kind == "ComponentGroupCondition":
                _keys(child, ("components",), ("projection","selection","sorting","group_types","aliases"))
                root.append(_group(child))
            else:
                raise ConditionError("ComponentSetの子要素が不正です")
    elif kind == "ComponentCondition":
        if len(types) != 1 or not set(types) <= COMPONENT_TYPES:
            raise ConditionError("ComponentConditionに指定できないtypesです")
        root.append(_component(body))
    elif kind == "ComponentGroupCondition":
        if len(types) != 1 or not set(types) <= COMPONENT_TYPES:
            raise ConditionError("ComponentGroupConditionに指定できないtypesです")
        _keys(body, ("components",), ("projection", "selection", "sorting", "group_types", "aliases"))
        root.append(_group(body))
    elif kind in ("ResultCondition", "EventCondition"):
        supported = RESULT_TYPES if kind == "ResultCondition" else EVENT_TYPES
        if not set(types) <= supported:
            raise ConditionError(f"{kind}に指定できないtypesです")
        _keys(body, (), ("projection", "selection", "sorting"))
        # FW拡張: typeは空白区切りで検索対象の種類を表現する。
        node = _element(FW_NS, kind, {"type": " ".join(types)})
        _add_clauses(node, body, allow_projection=kind != "EventCondition",
                     allow_sorting=kind != "EventCondition")
        root.append(node)
    else:
        raise ConditionError(f"未対応の条件要素: {kind}")
    return root


# 確認用
def validate_condition(condition):
    """内部構造とXML生成に必要な項目を検証する。"""
    _build_condition(condition)


# 外部からXML生成を要求されたときに実行される関数
def generate_condition_xml(condition):
    if condition is None:
        return ""
    root = _build_condition(condition)
    xml = ET.tostring(root, encoding="unicode")
    try:
        ET.fromstring(xml)  # XML標準で許可されていない文字等を検出
    except ET.ParseError as exc:
        raise ConditionError("XMLとして不正な文字が含まれています") from exc
    if len(xml) > 65536:
        raise ConditionError("Conditionが大きすぎます")
    return xml

## ====RoISのCondition構造の生成====


## ====Condition構築用の補助関数====
# Selection用の辞書に変換
def predicate(operator, **operands):
    data = {"operator": operator, **deepcopy(operands)}
    return data


# 等価比較
def equal(property, value, **options):
    return predicate("PropertyIsEqualTo", property=property, value=value, **options)

# 論理積
def AND(*conditions):
    return predicate("And", conditions=list(conditions))

# 論理和
def OR(*conditions):
    return predicate("Or", conditions=list(conditions))

# 否定
def NOT(condition):
    return predicate("Not", conditions=[condition])

# Sortiong生成
def sort_by(property, order="ASC"):
    data = {"property": property, "order": order}
    return data


# Component単体の条件を生成
def component_condition(selection=None, **options):
    data = deepcopy(options)
    if selection is not None:
        data["selection"] = deepcopy(selection)
    return data


# Condition全体の辞書を生成
def create_condition(types, *, projection=None, selection=None, sorting=None,
                     **options):
    """呼び出し側が決定した変数から共通Condition辞書を構築する

    types: 必須の検索対象リスト（例: ["Component"]）。
    projection, selection, sorting: 省略可能(Noneは省略を表す)
    options: components, group_types, aliases, conditions, kind,
             component_type, id, modeなど既存Condition形式の追加項目
    """
    data = {"types": deepcopy(types), **deepcopy(options)}
    for key, value in (("projection", projection), ("selection", selection),
                       ("sorting", sorting)):
        if value is not None:
            data[key] = deepcopy(value)
    return data
