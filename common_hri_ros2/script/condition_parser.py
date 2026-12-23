"""Condition解析・評価

"""
import math
import operator
import re
import sys
from pathlib import Path
from datetime import datetime, timezone
from copy import deepcopy
import xml.etree.ElementTree as ET
script_dir = str(Path(__file__).resolve().parent)
if script_dir not in sys.path:
    sys.path.insert(0, script_dir)
from condition_generator import (
    ConditionError, FES_NS, UNR_NS, GML_NS, FW_NS, LOGICAL, SPATIAL,
    TEMPORAL, RESULT_TYPES, EVENT_TYPES, _predicate, _geometry, _time,
)

# 演算子の対応付け
COMPARISONS = {
    "PropertyIsEqualTo": operator.eq,
    "PropertyIsNotEqualTo": operator.ne,
    "PropertyIsGreaterThan": operator.gt,
    "PropertyIsGreaterThanOrEqualTo": operator.ge,
    "PropertyIsLessThan": operator.lt,
    "PropertyIsLessThanOrEqualTo": operator.le,
}

## ====XML解析用の補助関数====
# 名前空間と要素名の合体
def _tag(ns, name):
    return f"{{{ns}}}{name}"


# XML要素の確認
def _check(element, attributes=(), allow_text=False):
    unknown = set(element.attrib) - set(attributes)
    if unknown:
        raise ConditionError(f"未対応のXML属性: {unknown}")
    if not allow_text and (element.text or "").strip():
        raise ConditionError("予期しないテキストです")
    if any((ch.tail or "").strip() for ch in element):
        raise ConditionError("予期しないテキストです")


# XML要素内の文字列を取得
def _text(element, tag, *, strip=True, allow_empty=False):
    if element.tag != tag:
        raise ConditionError(f"期待する要素: {tag}")
    _check(element, allow_text=True)
    if len(element):
        raise ConditionError("複合値は未対応です")
    value = element.text or ""
    if strip:
        value = value.strip()
    if not value and not allow_empty:
        raise ConditionError("空の値は指定できません")
    return value


# <fes:ValueReference>を取得
def _ref(node):
    path = _text(node, _tag(FES_NS, "ValueReference"))
    if any(not key for key in path.split("/")):
        raise ConditionError("属性パスが不正です")
    return path


# <fes:Literal>を取得
def _lit(node):
    return _text(node, _tag(FES_NS, "Literal"), strip=False, allow_empty=True)


# 座標情報の整形
def _numbers(value):
    try:
        return [float(x) for x in value.split()]
    except ValueError as exc:
        raise ConditionError("座標が不正です") from exc

# 座標情報の取得
def _read_geometry(node):
    ns = GML_NS
    if node.tag == _tag(ns, "Envelope"):
        _check(node, ("srsName",))
        if len(node) != 2:
            raise ConditionError("Envelopeの構造が不正です")
        result = {"type": "Envelope", "srsName": node.get("srsName"),
                  "lower": _numbers(_text(node[0], _tag(ns, "lowerCorner"))),
                  "upper": _numbers(_text(node[1], _tag(ns, "upperCorner")))}
    elif node.tag == _tag(ns, "Point"):
        _check(node, ("srsName", _tag(ns, "id")))
        if len(node) != 1:
            raise ConditionError("Pointの構造が不正です")
        result = {"type": "Point", "srsName": node.get("srsName"), "id": node.get(_tag(ns, "id")),
                  "coordinates": _numbers(_text(node[0], _tag(ns, "pos")))}
    else:
        raise ConditionError("GMLはEnvelope/Pointのみ対応します")
    _geometry(result)
    return result


# 時間情報の取得
def _read_time(node):
    ns = GML_NS
    _check(node, (_tag(ns, "id"),))
    if node.tag == _tag(ns, "TimeInstant") and len(node) == 1:
        result = {"type": "TimeInstant", "id": node.get(_tag(ns, "id")),
                  "position": _text(node[0], _tag(ns, "timePosition"))}
    elif node.tag == _tag(ns, "TimePeriod") and len(node) == 2:
        result = {"type": "TimePeriod", "id": node.get(_tag(ns, "id")),
                  "begin": _text(node[0], _tag(ns, "beginPosition")),
                  "end": _text(node[1], _tag(ns, "endPosition"))}
    else:
        raise ConditionError("GMLはTimeInstant/TimePeriodのみ対応します")
    _time(result)
    _interval(result)
    return result

## ====XML解析用の補助関数終わり====


## ====FES条件の解析====
# Selection辞書の生成
def _parse_predicate(element, depth=0):
    if depth > 32:
        raise ConditionError("条件の入れ子が深すぎます")
    if not element.tag.startswith(f"{{{FES_NS}}}"):
        raise ConditionError("未対応の条件要素です")

    # 演算子の取得
    op = element.tag.split("}", 1)[1]
    node = {"operator": op}

    # 論理演算
    if op in LOGICAL:
        _check(element)
        if (len(element) != 1 if op == "Not" else len(element) < 2):
            raise ConditionError("論理演算の引数の個数が不正です")
        node["conditions"] = [_parse_predicate(child, depth+1) for child in element]

    # 比較演算とその他の比較演算
    elif op in COMPARISONS or op == "PropertyIsLike":
        attrs = ("matchCase", "matchAction") if op in COMPARISONS else ("wildCard", "singleChar", "escapeChar")
        _check(element, attrs)
        if len(element) != 2:
            raise ConditionError("比較演算の引数の個数が不正です")
        node.update(property=_ref(element[0]), value=_lit(element[1]))
        for k, v in element.attrib.items():
            if k == "matchCase":
                if v not in ("true", "false", "1", "0"):
                    raise ConditionError("matchCaseの値が不正です")
                v = v in ("true", "1")
            node[k] = v
        if op == "PropertyIsLike" and any(key not in node for key in attrs):
            raise ConditionError("PropertyIsLikeの必須属性がありません")
    elif op in ("PropertyIsNull", "PropertyIsNil"):
        _check(element, ("nilReason",) if op == "PropertyIsNil" else ())
        if len(element) != 1:
            raise ConditionError("Null/Nilの引数の個数が不正です")
        node["property"] = _ref(element[0])
        node.update(element.attrib)
    elif op == "PropertyIsBetween":
        _check(element)
        if len(element) != 3:
            raise ConditionError("Betweenの引数の個数が不正です")
        node["property"] = _ref(element[0])
        for element2, name, key in zip(element[1:], ("LowerBoundary", "UpperBoundary"), ("lower","upper")):
            _check(element2)
            if element2.tag != _tag(FES_NS, name) or len(element2) != 1:
                raise ConditionError("Betweenの範囲が不正です")
            node[key] = _lit(element2[0])

    # 空間演算
    elif op in SPATIAL:
        _check(element)
        distance = op in ("DWithin", "Beyond")
        if len(element) != (3 if distance else 2):
            raise ConditionError("空間演算の引数の個数が不正です")
        node["property"] = _ref(element[0])
        if op == "Within" and element[1].tag == _tag(FES_NS, "Literal"):
            node["value"] = _lit(element[1])  # Annex Fの場所名の例
        else:
            node["geometry"] = _read_geometry(element[1])
        if distance:
            d = element[2]
            _check(d, ("uom",), allow_text=True)
            if d.tag != _tag(FES_NS, "Distance") or len(d):
                raise ConditionError("Distanceが必要です")
            try:
                node["distance"] = float(d.text or "")
            except ValueError as exc:
                raise ConditionError("Distanceが不正です") from exc
            node["uom"] = d.get("uom")

    # 時間演算
    elif op in TEMPORAL:
        _check(element)
        if len(element) != 2:
            raise ConditionError("時間演算の引数の個数が不正です")
        node.update(property=_ref(element[0]), time=_read_time(element[1]))

    # 識別子を直接指定
    elif op == "ResourceId":
        _check(element, ("rid",))
        if len(element):
            raise ConditionError("ResourceIdの子要素は未対応です")
        node["rid"] = element.get("rid")
    else:
        raise ConditionError(f"未対応の演算: {op}")

    # 妥当性確認
    _predicate(node, depth)  # 生成側と同じ構造制約を適用
    return node


# fes:Filter 内部にある演算子の取得
def _parse_filter(node):
    _check(node)
    if len(node) == 0:  # Annex Fの空filterとの互換
        return None
    if len(node) != 1:
        # ISO 19143はResourceIdの複数指定を認める（ORと同等）
        if all(ch.tag == _tag(FES_NS, "ResourceId") for ch in node):
            return {"operator": "ResourceIds", "conditions": [_parse_predicate(ch) for ch in node]}
        raise ConditionError("Filterには1つの述語を指定してください")
    return _parse_predicate(node[0])


# Projectionで指定された属性名の一覧を取得
def _parse_projection(node):
    _check(node)
    if not len(node):
        raise ConditionError("Projectionには項目が必要です")
    paths = [_text(ch, _tag(FW_NS, "PropertyName")) for ch in node]
    if len(paths) != len(set(paths)):
        raise ConditionError("Projection内の項目が重複しています")
    return paths


# fes:SortBy 内部のソート条件を辞書化
def _parse_sort(node):
    _check(node)
    if not len(node):
        raise ConditionError("SortByには項目が必要です")
    result = []
    for ch in node:
        _check(ch)
        if ch.tag != _tag(FES_NS, "SortProperty") or len(ch) not in (1,2):
            raise ConditionError("SortPropertyの構造が不正です")
        order = _text(ch[1], _tag(FES_NS, "SortOrder")) if len(ch) == 2 else "ASC"
        if order not in ("ASC","DESC"):
            raise ConditionError("SortOrderはASC/DESCです")
        result.append({"property": _ref(ch[0]), "order": order})
    return result

## ====FES条件の解析おわり====


## ====Condition全体の解析====
# Conditionの種類や内部構造の解析
def _parse_node(node):
    kind = node.tag

    # 必要な情報を格納
    data = {"projection": [], "selection": None, "sorting": []}
    if kind == _tag(UNR_NS, "ComponentCondition"):
        _check(node, ("id", "type", "mode"))
        if node.get("mode", "exclusive") != "exclusive":
            raise ConditionError("現在はexclusiveのみ対応します")
        data.update(kind="ComponentCondition", component_type=node.get("type",""),
                    id=node.get("id",""), types=["Component"])
    elif kind == _tag(UNR_NS, "ComponentGroupCondition"):
        _check(node, ("types", "aliases"))
        types, aliases = node.get("types","").split(), node.get("aliases","").split()
        if aliases and (len(types) != len(aliases) or len(set(aliases)) != len(aliases)):
            raise ConditionError("グループのtypesとaliasesが不正です")
        data.update(kind="ComponentGroupCondition", group_types=types, aliases=aliases,
                    components=[], types=["Component"])
    elif kind in (_tag(FW_NS,"ResultCondition"), _tag(FW_NS,"EventCondition")):
        _check(node, ("type",))
        kind = kind.split("}",1)[1]
        types = node.get("type","").split()
        allowed = RESULT_TYPES if kind == "ResultCondition" else EVENT_TYPES
        if not types or len(set(types)) != len(types) or not set(types) <= allowed:
            raise ConditionError("検索対象の種類が不正です")
        data.update(kind=kind, types=types)
    else:
        raise ConditionError(f"未対応の条件要素: {kind}")
    seen = set()

    # XMLの子要素の確認
    for child in node:
        if child.tag == _tag(FW_NS,"Projection"):
            key, value = "projection", _parse_projection(child)
        elif child.tag == _tag(FES_NS,"SortBy"):
            key, value = "sorting", _parse_sort(child)
        elif child.tag in (_tag(FES_NS,"Filter"), _tag(FES_NS,"filter")):
            key, value = "selection", _parse_filter(child)
        elif child.tag.startswith(f"{{{FES_NS}}}"):
            key, value = "selection", _parse_predicate(child)  # Annex F直下条件
        elif child.tag == _tag(UNR_NS,"ComponentCondition") and data["kind"] == "ComponentGroupCondition":
            data["components"].append(_parse_node(child))
            continue
        else:
            raise ConditionError(f"未対応の子要素: {child.tag}")
        if key in seen:
            raise ConditionError(f"{key}が重複しています")
        seen.add(key)
        data[key] = value
    if data["kind"] == "ComponentGroupCondition":
        ids = [c["id"] for c in data["components"] if c["id"]]
        if not data["components"] or len(ids) != len(set(ids)):
            raise ConditionError("グループの子条件が空、またはidが重複しています")
    if data["kind"] == "EventCondition" and (data["projection"] or data["sorting"]):
        raise ConditionError("EventConditionはProjection/Sortingに対応しません")
    return data


# Condition XML全体を辞書に変換
def parse_query(condition):
    # XML文字列の正当性確認
    if not isinstance(condition, str):
        raise ConditionError("ConditionはXML文字列です")
    if not condition.strip():
        return None
    if len(condition) > 65536 or "<!DOCTYPE" in condition or "<!ENTITY" in condition:
        raise ConditionError("未対応のXML宣言またはサイズです")

    # XMLツリーに変換
    try:
        root = ET.fromstring(condition.strip())
    except ET.ParseError as exc:
        raise ConditionError("不正なXML形式です") from exc
    _check(root)

    # ルート要素の確認
    if root.tag != _tag(UNR_NS,"SearchCondition") or not len(root):
        raise ConditionError("SearchConditionの子要素が必要です")

    # 各子要素の解析
    data = [_parse_node(child) for child in root]

    # Condition辞書の作成
    if len(data) == 1:
        return data[0]
    if any(x["kind"] not in ("ComponentCondition","ComponentGroupCondition") for x in data):
        raise ConditionError("複数の検索対象はコンポーネント条件のみ対応します")
    return {"kind":"ComponentSet", "types":["Component"], "conditions":data,
            "projection":[], "selection":None, "sorting":[]}

## ====Condition全体の解析終わり====


## ====条件判定====
# 条件のある属性の値を取得
def get_property(data, path):
    value = data
    if isinstance(value, dict) and path in value:
        return value[path]
    for key in path.split("/"):
        if not isinstance(value, dict) or key not in value:
            raise ConditionError(f"評価に必要な属性がありません: {path}")
        value = value[key]
    return value


# XMLと実際のデータ型を揃える
def _literal_as(actual, literal):
    if isinstance(actual, bool):
        if literal not in ("true","false","1","0"):
            raise ValueError()
        return literal in ("true","1")
    if isinstance(actual, int):
        return int(literal)
    if isinstance(actual, float):
        expected = float(literal)
        if not (math.isfinite(actual) and math.isfinite(expected)):
            raise ValueError()
        return expected
    if isinstance(actual, str):
        return literal
    if isinstance(actual, datetime):
        return _instant(literal)
    raise ValueError()


# 比較演算
def compare_values(operation, actual, literal, match_case=True):
    try:
        expected = _literal_as(actual, literal)
        if isinstance(actual, (str,bool)) and operation not in ("PropertyIsEqualTo","PropertyIsNotEqualTo"):
            raise ValueError()
        if isinstance(actual,str) and not match_case:
            actual, expected = actual.casefold(), expected.casefold()
        return COMPARISONS[operation](actual, expected)
    except (ValueError, TypeError, OverflowError) as exc:
        raise ConditionError("比較値の型または演算が不正です") from exc


# 複数の値を持つ場合用
def _match_values(value, match_action, callback):
    values = value if isinstance(value,list) else [value]
    matches = [callback(v) for v in values]
    return {"Any": any(matches), "All": bool(matches) and all(matches),
            "One": sum(matches) == 1}[match_action]


# 文字列比較
def _like(value, node):
    if not isinstance(value,str):
        raise ConditionError("Likeには文字列が必要です")
    pattern = node["value"]
    regex = ""
    i = 0
    while i < len(pattern):
        c = pattern[i]
        if c == node["escapeChar"]:
            i += 1
            if i == len(pattern):
                raise ConditionError("LikeのescapeCharが不正です")
            regex += re.escape(pattern[i])
        elif c == node["wildCard"]:
            regex += ".*"
        elif c == node["singleChar"]:
            regex += "."
        else:
            regex += re.escape(c)
        i += 1
    return re.fullmatch(regex, value, flags=re.DOTALL) is not None


# 時間演算
def _instant(value):
    try:
        dt = value if isinstance(value,datetime) else datetime.fromisoformat(value.replace("Z","+00:00"))
        if dt.tzinfo is None or dt.utcoffset() is None:
            raise ValueError()
        return dt.astimezone(timezone.utc)
    except (ValueError, TypeError, AttributeError, OverflowError) as exc:
        raise ConditionError("時刻にはタイムゾーン付きISO 8601が必要です") from exc

def _interval(value):
    if isinstance(value,(str,datetime)):
        t = _instant(value)
        return t,t
    if not isinstance(value,dict):
        raise ConditionError("時刻・期間の形式が不正です")
    if value.get("type") == "TimeInstant":
        a = b = _instant(value.get("position"))
    elif value.get("type") == "TimePeriod":
        a,b = _instant(value.get("begin")), _instant(value.get("end"))
    else:
        raise ConditionError("時刻・期間の種類が不正です")
    if a>b:
        raise ConditionError("期間の開始が終了より後です")
    return a,b

def _eval_time(op, actual, expected):
    a,b = _interval(actual)
    c,d = _interval(expected)
    return {"After": a>d, "Before": b<c, "Begins": a==c and b<d,
            "BegunBy": a==c and b>d, "Ends": b==d and a>c, "EndedBy": b==d and a<c,
            "During": c<a and b<d, "TContains": a<c and d<b, "TEquals": a==c and b==d,
            "Meets": b==c, "MetBy": a==d,
            "TOverlaps": a<c<b<d, "OverlappedBy": c<a<d<b,
            "AnyInteracts": a<=d and c<=b}[op]


# 空間演算
def _box(value):
    if not isinstance(value,dict):
        raise ConditionError("位置情報にはGML相当の辞書が必要です")
    kind = value.get("type")
    if kind == "Point":
        lo = hi = value.get("coordinates")
    elif kind == "Envelope":
        lo,hi = value.get("lower"),value.get("upper")
    else:
        raise ConditionError("空間評価はPoint/Envelopeのみ対応します")
    if not (isinstance(lo,(list,tuple)) and isinstance(hi,(list,tuple)) and len(lo)==len(hi)==2
            and all(isinstance(x,(int,float)) and not isinstance(x,bool) and math.isfinite(x) for x in [*lo,*hi])
            and all(x<=y for x,y in zip(lo,hi)) and isinstance(value.get("srsName"),str) and value["srsName"]):
        raise ConditionError("同一CRSの2次元Point/Envelopeのみ評価できます")
    if kind == "Envelope" and any(x==y for x,y in zip(lo,hi)):
        raise ConditionError("幅または高さ0のEnvelopeは評価未対応です")
    return kind,tuple(lo),tuple(hi)

def _eval_space(op, actual, node):
    if "value" in node:  # Annex F.2の場所名
        if not isinstance(actual,str):
            raise ConditionError("場所名のWithinは文字列にのみ対応します")
        return actual == node["value"]
    expected = node["geometry"]
    k,a,b = _box(actual)
    l,c,d = _box(expected)
    if actual["srsName"] != expected["srsName"]:
        raise ConditionError("CRSが一致しません（座標変換は未対応）")
    contact = all(x<=v and u<=y for x,y,u,v in zip(a,b,c,d))
    eq = k==l and a==c and b==d
    def within(ak,al,ah,bk,bl,bh):
        if bk=="Point":
            return ak=="Point" and al==bl
        if ak=="Point":
            return all(x<u<y for x,u,y in zip(bl,al,bh))
        return all(x<=u and v<=y for x,y,u,v in zip(bl,bh,al,ah))
    aw = within(k,a,b,l,c,d)
    bw = within(l,c,d,k,a,b)
    if k==l=="Envelope":
        interior = all(max(x,u)<min(y,v) for x,y,u,v in zip(a,b,c,d))
    elif k==l=="Point":
        interior = eq
    else:
        interior = aw or bw
    if op in ("DWithin","Beyond"):
        # 緯度経度などをメートルとして扱わない。呼出元が平面座標の単位を明示する。
        if actual.get("cartesian") is not True or actual.get("uom") != node["uom"]:
            raise ConditionError("距離評価にはcartesian=Trueと一致するuomが必要です")
        dist = math.hypot(*(max(x-v,u-y,0) for x,y,u,v in zip(a,b,c,d)))
        return dist<=node["distance"] if op=="DWithin" else dist>node["distance"]
    return {"Equals":eq, "Disjoint":not contact, "Intersects":contact, "BBOX":contact,
            "Within":aw, "Contains":bw, "Touches":contact and not interior,
            "Overlaps":k==l=="Envelope" and interior and not aw and not bw,
            "Crosses":False}[op]  # Pointと面のみのため交差(crosses)は成立しない


# Selectionの条件評価
def evaluate_condition(predicate, data):
    if predicate is None:
        return True
    node = predicate
    op = node["operator"]
    if op in LOGICAL or op == "ResourceIds":
        results = [evaluate_condition(ch,data) for ch in node["conditions"]]
        return all(results) if op=="And" else not results[0] if op=="Not" else any(results)
    if op=="ResourceId":
        return get_property(data,"Identifier")==node["rid"]
    value = get_property(data,node["property"])
    if op in COMPARISONS:
        return _match_values(value,node.get("matchAction","Any"),
                             lambda v: compare_values(op,v,node["value"],node.get("matchCase",True)))
    if op=="PropertyIsLike":
        return _match_values(value,"Any",lambda v:_like(v,node))
    if op=="PropertyIsNull":
        return value is None
    if op=="PropertyIsNil":
        return (isinstance(value,dict) and value.get("nil") is True
                and ("nilReason" not in node or value.get("nilReason")==node["nilReason"]))
    if op=="PropertyIsBetween":
        low,high = node["lower"],node["upper"]
        return _match_values(value,"Any",lambda v: all([
            compare_values("PropertyIsGreaterThanOrEqualTo",v,low),
            compare_values("PropertyIsLessThanOrEqualTo",v,high)]))
    if op in TEMPORAL:
        return _eval_time(op,value,node["time"])
    if op in SPATIAL:
        return _eval_space(op,value,node)
    raise ConditionError(f"未対応の演算: {op}")


# 評価対象のデータが辞書リストになっているか確認
def _rows(records):
    if not isinstance(records,(list,tuple)) or any(not isinstance(r,dict) for r in records):
        raise ConditionError("評価対象は辞書のリストです")
    return list(records)


# 並び替え
def _sort(records, sorting):
    result = list(records)
    for item in reversed(sorting):
        try:
            result.sort(key=lambda r:get_property(r,item["property"]),reverse=item["order"]=="DESC")
        except TypeError as exc:
            raise ConditionError("ソート対象の型が比較できません") from exc
    return result


# Projectionで指定された属性のみ抽出
def _project(records, projection):
    if not projection:
        return deepcopy(records)
    return [{path:deepcopy(get_property(r,path)) for path in projection} for r in records]


# 評価関数にはparse_query()で解析済みの辞書（条件なしの場合はNone）を渡す
def _check_parsed_condition(data):
    if data is not None and (not isinstance(data, dict) or "kind" not in data):
        raise ConditionError("parse_query()で解析したCondition辞書が必要です")


# ResultConditionの処理
def apply_condition(data, records, *, resource_type=None):
    """解析済みResultConditionに対し Selection -> Sorting -> Projectionを実施。

    resource_typeはAPIが用意したデータ集合の種類。複数types指定時は明示必須。
    ResultListのwire formatは決め打ちせず、辞書リストに変換するのはAPI側。
    """
    _check_parsed_condition(data)
    rows = _rows(records)
    if data is None:
        return deepcopy(rows)
    if data["kind"]!="ResultCondition":
        raise ConditionError("apply_condition()はResultCondition用です")
    if resource_type is None and len(data["types"])>1:
        raise ConditionError("複数typesにはresource_typeの指定が必要です")
    if resource_type is not None and resource_type not in data["types"]:
        return []
    matched = [row for row in rows if evaluate_condition(data["selection"],row)]
    return _project(_sort(matched,data["sorting"]),data["projection"])


# subscribeの通知対象か判定
def event_matches(data, event):
    _check_parsed_condition(data)
    if data is None:
        return True
    if data["kind"]!="EventCondition":
        raise ConditionError("event_matches()はEventCondition用です")
    return evaluate_condition(data["selection"],event)

## ====条件判定終わり====


## ====コンポーネント・エンジンの検索====
# ComponentConditionに一致するコンポーネントを検索
def _component_matches(data, rows):
    component_type = data["component_type"]
    matched = []
    for row in rows:
        identifier = get_property(row,"Identifier")
        if component_type and row.get("Type",identifier)!=component_type:
            continue
        if evaluate_condition(data["selection"],row):
            matched.append(row)
    return _sort(matched,data["sorting"])

# 複数のComponentConditionに対応
def _group_matches(data, rows, group_data):
    if data["kind"]=="ComponentCondition":
        return _component_matches(data,rows)
    if data["kind"]=="ComponentSet":
        children = data["conditions"]
    elif data["kind"]=="ComponentGroupCondition":
        if data["selection"] is not None:
            if group_data is None:
                raise ConditionError("グループの条件評価にはgroup_dataが必要です")
            if any(alias not in group_data for alias in data["aliases"]):
                raise ConditionError("グループの別名に対応する情報がありません")
            if not evaluate_condition(data["selection"],group_data):
                return []
        children = data["components"]
    else:
        raise ConditionError("コンポーネント検索用の条件ではありません")
    # 同一Engine内で全条件が成立することを要求
    matches = [_group_matches(child,rows,group_data) for child in children]
    if any(not group for group in matches):
        return []
    matched = {get_property(r,"Identifier") for group in matches for r in group}
    return [row for row in rows if get_property(row,"Identifier") in matched]


# Projectionの存在確認
def _has_projection(data):
    return (bool(data.get("projection")) or any(_has_projection(ch)
            for ch in data.get("components",[])+data.get("conditions",[])))

# Sortingの存在確認
def _has_sort(data):
    return (bool(data.get("sorting")) or any(_has_sort(ch)
            for ch in data.get("components",[])+data.get("conditions",[])))


# 条件に一致するコンポーネント識別子を返却
def select_components(data, components_data, *, group_data=None):
    rows = _rows(components_data)
    _check_parsed_condition(data)
    if data is None:
        return [row["Identifier"] for row in rows]
    if _has_projection(data):
        raise ConditionError("識別子を返すAPIではProjectionを指定できません")
    if data["kind"]!="ComponentCondition" and _has_sort(data):
        raise ConditionError("グループ条件のSortingは適用対象が未定義です")
    return [row["Identifier"] for row in _group_matches(data,rows,group_data)]


# 条件に一致するEngine Profileを返却
def select_engine(data, engine_profile, components_data, *, group_data=None):
    _check_parsed_condition(data)
    if data is None:
        return engine_profile
    if _has_projection(data) or _has_sort(data):
        raise ConditionError("Engine Profileの投影/ソートはAPI側で実装する必要があります")
    if group_data is None and isinstance(engine_profile,dict):
        group_data = engine_profile
    matched = _group_matches(data,_rows(components_data),group_data)
    if not matched:
        return None
    return engine_profile
