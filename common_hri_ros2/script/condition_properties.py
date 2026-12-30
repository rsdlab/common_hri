"""APIごとのCondition指定可能項目の取得（ROS非依存）

固定項目とMessageProfile由来の項目を分離する

属性名：条件指定の対象となる情報（Name, Status等）
条件要素：属性をなんのために使用するか（projection, Selection, Sorting)
"""
from pathlib import Path
import xml.etree.ElementTree as ET
import sys

# 同一ディレクトリ内の共通モジュールを読み込む
script_dir = str(Path(__file__).resolve().parent)
if script_dir not in sys.path:
    sys.path.insert(0, script_dir)
from condition_generator import ConditionError, validate_condition

# 名前空間
XSI_NS = "http://www.w3.org/2001/XMLSchema-instance"

# type定義
API_TYPES = {
    "get_profile": "EngineProfile",
    "search": "Component",
    "bind_any": "Component",
    "subscribe": "Event",
    "get_error_detail": "ErrorDetail",
    "get_command_result": "CommandResult",
    "query": "QueryResult",
    "get_event_detail": "EventDetail",
}

# ---固定項目定義---
# "属性名": ("データ型名", "説明", 実行時情報が必要か)

# get_profile, search, bind_any用
_COMPONENT_FIELDS = {
    "Name": ("String", "コンポーネント名"),
    "Identifier": ("RoIS_Identifier", "コンポーネント識別子"),
    "Status": ("Component_Status", "コンポーネントの実行時状態"),
}

# subscribe用
_EVENT_FIELDS = {
    "event_type": ("String", "イベント種別"),
    "expire": ("DateTime", "詳細情報を取得できる期限"),
}

# ---読み込むprofile定義---
# get_error_detail, get_command_result, query, get_event_detail用
_MESSAGE_TYPES = {
    "query": ("QueryMessageProfileType",),
    "get_command_result": ("CommandResultMessageProfileType",
                           "CommandMessageProfileType"),
    "get_event_detail": ("EventDetailMessageProfileType",
                         "EventMessageProfileType"),
    "get_error_detail": ("ErrorDetailMessageProfileType",),
}


# 属性情報の辞書化
def _field(name, data_type_ref, description, clauses, data_type=None):
    return {"name": name, "data_type_ref": data_type_ref,
            "data_type": data_type,
            "description": description,
            "clauses": list(clauses)}


# 使用する固定項目の選択と条件要素の決定
def _fixed_properties(api):
    fields = _EVENT_FIELDS if api == "subscribe" else _COMPONENT_FIELDS
    result = {}
    for name, (type_name, description) in fields.items():
        if api == "subscribe":
            clauses = ("selection",)
        elif api == "get_profile":
            clauses = ("selection",)
        else:
            clauses = ("selection", "sorting")
        result[name] = _field(name, None, description, clauses, data_type=type_name)
    return result


# profileの読み込み
def _load_root(profile):
    if isinstance(profile, ET.Element):
        return profile
    if isinstance(profile, ET.ElementTree):
        return profile.getroot()
    try:
        if isinstance(profile, str) and profile.lstrip().startswith("<"):
            return ET.fromstring(profile)
        if isinstance(profile, (str, Path)):
            return ET.parse(profile).getroot()
    except (OSError, ET.ParseError) as exc:
        raise ConditionError(f"Profileを読み込めません: {exc}") from exc
    raise ConditionError("ProfileはXML文字列・ファイルパス・Element/ElementTreeです")


# 名前空間の取得
def _namespace(tag):
    if not isinstance(tag, str) or not tag.startswith("{"):
        raise ConditionError("Profileの名前空間がありません")
    return tag[1:].split("}", 1)[0]


# 名前空間と要素名の合体
def _tag(ns, name):
    return f"{{{ns}}}{name}"


# 属性値の取得
def _required_attr(element, key, label):
    value = element.get(key)
    if not value or not value.strip():
        raise ConditionError(f"{label}が定義されていません")
    return value.strip()


# MessageProfileの取得
def _message_profile(api, profile, message_name):
    # profileの読み込み
    if not isinstance(message_name, str) or not message_name.strip():
        raise ConditionError(f"{api}には対象MessageProfileの名前が必要です")
    root = _load_root(profile)
    ns = _namespace(root.tag)

    # MessageProfileの一覧を取得
    if root.tag == _tag(ns, "MessageProfile"):
        messages = [root]
    elif root.tag in {_tag(ns, "RoISComponentProfile"), _tag(ns, "RoISEngineProfile")}:
        # サブコンポーネントの同名MessageProfileの誤選択回避
        messages = root.findall(_tag(ns, "MessageProfile"))
    else:
        raise ConditionError("RoISComponentProfile/RoISEngineProfile/MessageProfileが必要です")
    
    # メッセージ名で絞り込み
    named = [m for m in messages if m.get(_tag(ns, "name")) == message_name]

    # Messageprofileの種類で絞り込み
    for profile_type in _MESSAGE_TYPES[api]:
        matches = [m for m in named
                   if m.get(_tag(XSI_NS, "type"), "").split(":")[-1] == profile_type]
        if len(matches) > 1:
            raise ConditionError(f"MessageProfileが重複しています: {message_name}")
        if matches:
            # 旧CommandMessageProfileは結果を明示している場合のみ利用
            if profile_type == "CommandMessageProfileType" and not matches[0].findall(_tag(ns, "Results")):
                continue
            return matches[0], ns
    raise ConditionError(f"{api}のMessageProfileが見つかりません: {message_name}")


# 指定可能な属性情報の取得
def get_available_properties(api, *, profile=None, message_name=None):
    # 固定の場合
    if api in ("get_profile", "search", "bind_any", "subscribe"):
        return _fixed_properties(api)
    if api not in _MESSAGE_TYPES:
        raise ConditionError(f"未対応のAPI: {api}")
    
    # MessageProfileの取得
    message, ns = _message_profile(api, profile, message_name)

    # Resultの取得
    fields = {}
    for result in message.findall(_tag(ns, "Results")):
        # 属性名，データ型の取得
        name = _required_attr(result, _tag(ns, "name"), "Resultsのname")
        if name in fields:
            raise ConditionError(f"Resultsのnameが重複しています: {name}")
        refs = result.findall(_tag(ns, "data_type_ref"))
        if len(refs) != 1:
            raise ConditionError(f"{name}のdata_type_refは1件必要です")
        ref = _required_attr(refs[0], _tag(ns, "code"), f"{name}のdata_type_ref/code")
        # 辞書化
        fields[name] = _field(
            name,
            ref,
            result.get(_tag(ns, "description"), ""),
            ("projection", "selection", "sorting")
        )
    return fields


# 作成された条件に関して対象APIとの整合性を確認
def validate_condition_properties(api, condition, *, profile=None, message_name=None):
    # conditionの存在，データ構造の確認
    if api not in API_TYPES:
        raise ConditionError(f"未対応のAPI: {api}")
    if condition is None:
        return
    validate_condition(condition)

    # typeの対応確認
    if condition["types"] != [API_TYPES[api]]:
        raise ConditionError(f"{api}にはtypes=[{API_TYPES[api]!r}]を指定してください")

    # 属性名と条件要素の確認    
    properties = get_available_properties(api, profile=profile, message_name=message_name)

    def check_property(path, clause):
        if path not in properties or clause not in properties[path]["clauses"]:
            raise ConditionError(f"{api}: {clause}に指定できない属性: {path}")

    def check_selection(selection):
        if selection is None:
            return
        if "property" in selection:
            check_property(selection["property"], "selection")
        for child in selection.get("conditions", []):
            check_selection(child)

    # 全体の確認
    def check_node(node):
        children = node.get("components", [])
        if children and node.get("selection") is not None:
            raise ConditionError("グループ全体のSelectionには別途group_dataの属性定義が必要です")
        for path in node.get("projection", []):
            check_property(path, "projection")
        check_selection(node.get("selection"))
        for sorting in node.get("sorting", []):
            check_property(sorting["property"], "sorting")
        for child in children + node.get("conditions", []):
            check_node(child)

    check_node(condition)
