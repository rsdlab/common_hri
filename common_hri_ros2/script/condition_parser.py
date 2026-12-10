"""Annex Fを参考にした条件解析・評価の部分実装（ROS非依存）"""
import operator
import math
import xml.etree.ElementTree as ET

UNR_NS = "http://www.irc.atr.jp/std/unr/0.1"
FES_NS = "http://www.opengis.net/fes/2.0"


class ConditionError(ValueError):
    """不正な条件または未対応の条件"""


def _tag(namespace, name):
    return f"{{{namespace}}}{name}"


def _check(element, attributes=(), allow_text=False):
    # 未対応の属性や混在テキストを黙って無視しない
    if set(element.attrib) - set(attributes):
        raise ConditionError("未対応のXML属性です")
    if not allow_text and (element.text or "").strip():
        raise ConditionError("予期しないテキストです")
    if any((child.tail or "").strip() for child in element):
        raise ConditionError("予期しないテキストです")


COMPARISONS = {
    "PropertyIsEqualTo": operator.eq,
    "PropertyIsNotEqualTo": operator.ne,
    "PropertyIsGreaterThan": operator.gt,
    "PropertyIsGreaterThanOrEqualTo": operator.ge,
    "PropertyIsLessThan": operator.lt,
    "PropertyIsLessThanOrEqualTo": operator.le,
}


def _parse_predicate(element, depth=0):
    """比較・論理条件を内部表現に変換する。"""
    if depth > 32:
        raise ConditionError("条件の入れ子が深すぎます")
    _check(element)
    if not element.tag.startswith(f"{{{FES_NS}}}"):
        raise ConditionError("未対応の条件要素です")
    name = element.tag.split("}", 1)[1]
    if name in ("And", "Or", "Not"):
        if (name == "Not" and len(element) != 1) or (name != "Not" and len(element) < 2):
            raise ConditionError("論理演算の引数の個数が不正です")
        return (name, [_parse_predicate(child, depth + 1) for child in element])
    if name not in COMPARISONS:
        raise ConditionError(f"未対応の演算: {name}")
    if len(element) != 2 or [child.tag for child in element] != [
        _tag(FES_NS, "ValueReference"), _tag(FES_NS, "Literal")]:
        raise ConditionError("比較条件にはValueReferenceとLiteralが必要です")
    for child in element:
        _check(child, allow_text=True)
        if len(child):
            raise ConditionError("複合値は未対応です")
    path = (element[0].text or "").strip()
    if not path or any(not key for key in path.split("/")):
        raise ConditionError("属性パスが不正です")
    return (name, path, (element[1].text or "").strip())


def parse_condition(condition):
    """XMLを検証し、typeと比較条件の内部表現を返す。"""
    if not condition.strip():
        return "", None
    if len(condition) > 65536 or "<!DOCTYPE" in condition or "<!ENTITY" in condition:
        raise ConditionError("未対応のXML宣言またはサイズです")
    try:
        root = ET.fromstring(condition.strip())
    except ET.ParseError as exc:
        raise ConditionError("不正なXML形式です") from exc
    _check(root)
    if root.tag != _tag(UNR_NS, "SearchCondition") or len(root) != 1:
        raise ConditionError("単一のComponentConditionのみ対応しています")
    component = root[0]
    if component.tag != _tag(UNR_NS, "ComponentCondition"):
        raise ConditionError("ComponentGroupConditionなどは未対応です")
    _check(component, ("id", "type", "mode"))
    if component.get("mode", "exclusive") != "exclusive":
        raise ConditionError("未対応のmodeです")
    component_type = component.get("type", "").strip()
    if len(component) == 0:
        return component_type, None
    if len(component) != 1:
        raise ConditionError("条件要素の個数が不正です")
    child = component[0]
    # Annex Fには小文字filterと直接のAndの両方が例示される
    if child.tag in (_tag(FES_NS, "filter"), _tag(FES_NS, "Filter")):
        _check(child)
        if len(child) == 0:
            return component_type, None
        if len(child) != 1:
            raise ConditionError("filterには条件を1つ指定してください")
        child = child[0]
    return component_type, _parse_predicate(child)


def get_property(data, path):
    """辞書の階層をたどり、指定された属性を取得する。"""
    value = data
    for key in path.split("/"):
        if not isinstance(value, dict) or key not in value:
            raise ConditionError(f"評価に必要な属性がありません: {path}")
        value = value[key]
    return value


def compare_values(operation, actual, literal):
    """属性値の型に合わせて比較する。暗黙の文字列大小比較は行わない。"""
    try:
        if isinstance(actual, bool):
            if literal not in ("true", "false"):
                raise ValueError()
            expected = literal == "true"
        elif isinstance(actual, int):
            expected = int(literal)
        elif isinstance(actual, float):
            expected = float(literal)
            if not math.isfinite(expected) or not math.isfinite(actual):
                raise ValueError()
        elif isinstance(actual, str):
            expected = literal
        else:
            raise ValueError()
        if operation not in ("PropertyIsEqualTo", "PropertyIsNotEqualTo") and isinstance(actual, (str, bool)):
            raise ValueError()
        return COMPARISONS[operation](actual, expected)
    except (ValueError, TypeError, OverflowError) as exc:
        raise ConditionError("比較値の型または演算が不正です") from exc


def evaluate_condition(predicate, data):
    """解析済みの条件を1つのComponentに対して評価する。"""
    if predicate is None:
        return True
    operation = predicate[0]
    if operation in ("And", "Or", "Not"):
        # 全条件を評価し、未対応属性を短絡評価で見落とさない
        results = [evaluate_condition(child, data) for child in predicate[1]]
        if operation == "And":
            return all(results)
        if operation == "Or":
            return any(results)
        return not results[0]
    _, path, literal = predicate
    return compare_values(operation, get_property(data, path), literal)


def select_components(condition, components_data):
    """条件に一致するComponentの識別子一覧を返す。"""
    component_type, predicate = parse_condition(condition)
    selected = []
    for data in components_data:
        identifier = data["Identifier"]
        # 現在のFWでは参照識別子をtypeとして扱う暫定マッピング
        if component_type and data.get("Type", identifier) != component_type:
            continue
        if evaluate_condition(predicate, data):
            selected.append(identifier)
    return selected

# 条件を満たすEngineを選択する
def select_engine(condition, engine_profile, components_data):
    selected_ids = select_components(condition, components_data)
    # エンジンプロファイルが要求コンポーネントを含んでいるか
    if condition.strip() and not selected_ids:
        return None
    return engine_profile
