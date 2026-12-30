"""Profileの読み込み・属性情報の収集・返却用XMLの生成（ROS非依存）"""

import xml.etree.ElementTree as ET
from pathlib import Path

# 名前空間の定義
ROIS_NS = "https://www.omg.org/RoIS/20260801"
GML_NS = "http://www.opengis.net/gml/3.2"
XSI_NS = "http://www.w3.org/2001/XMLSchema-instance"
NS = {"rois": ROIS_NS, "gml": GML_NS, "xsi": XSI_NS}

# XML出力時の接頭辞の固定
ET.register_namespace("rois", ROIS_NS)
ET.register_namespace("gml", GML_NS)
ET.register_namespace("xsi", XSI_NS)


# エンジンプロファイル（hri.xml）を読み込む
def load_engine_profile(path):
    root = ET.parse(path).getroot()
    if root.tag != f"{{{ROIS_NS}}}RoISEngineProfile":
        raise ValueError("Engine Profileのルート要素が不正です")
    return root

# コンポーネント要素を取得する
def _component_elements(root):
    return root.findall("rois:RoISComponent", NS)

# コンポーネントプロファイルを読み込む
def load_component_profiles(directory):
    profiles = {}

    # ディレクトリ内のXMLを読み込む
    for file_path in Path(directory).glob("*.xml"):
        root = ET.parse(file_path).getroot()

        # ルート要素を確認
        if root.tag != f"{{{ROIS_NS}}}RoISComponentProfile":
            raise ValueError(f"不正なComponent Profile: {file_path}")

        # コンポーネントの識別子を取得
        identifier = root.findtext("gml:identifier", namespaces=NS)
        if not identifier or not identifier.strip():
            raise ValueError(f"識別子が存在しません: {file_path}")
        identifier = identifier.strip()

        # 識別子の重複を確認
        if identifier in profiles:
            raise ValueError(f"識別子が重複しています: {identifier}")

        # 識別子をキーとしてXMLを保持
        profiles[identifier] = root

    return profiles

# Parameter Profileの属性情報を取得
def parse_parameter_profile(element):
    # パラメータ名・デフォルト値・説明を取得
    name = element.get(f"{{{ROIS_NS}}}name")
    default_value = element.get(f"{{{ROIS_NS}}}default_value")
    description = element.get(f"{{{ROIS_NS}}}description")

    # データ型の識別子を取得
    data_type = element.find("rois:data_type_ref", NS)
    if data_type is None:
        raise ValueError(f"data_type_refが存在しません: {name}")
    data_type_ref = data_type.get(f"{{{ROIS_NS}}}code")

    # 必須属性の確認
    if not name or not name.strip():
        raise ValueError("Parameter名が不正です")
    if not data_type_ref or not data_type_ref.strip():
        raise ValueError(f"データ型が不正です: {name}")

    return {
        "Name": name.strip(),
        "DataTypeRef": data_type_ref.strip(),
        "DefaultValue": default_value,
        "Description": description
    }

# Message Profileの属性情報を取得
def parse_message_profile(element):
    # メッセージの種類と名前を取得
    message_type = element.get(f"{{{XSI_NS}}}type")
    name = element.get(f"{{{ROIS_NS}}}name")

    # 必須情報の確認
    if not message_type or not name or not name.strip():
        raise ValueError("Message Profileが不正です")

    # Message Profileの共通属性を取得
    message = {
        "Type": message_type,
        "Name": name.strip(),
        "Results": [
            parse_parameter_profile(result)
            for result in element.findall("rois:Results", NS)
        ]
    }

    # Command Message Profile固有の属性（argument,timeout）を取得
    if message_type == "rois:CommandMessageProfileType":
        message["Arguments"] = [
            parse_parameter_profile(argument)
            for argument in element.findall("rois:Arguments", NS)
        ]
        timeout = element.get(f"{{{ROIS_NS}}}timeout")
        message["Timeout"] = (
            int(timeout) if timeout is not None else None
        )

    return message

# エンジンプロファイルに記載されたコンポーネントの要素をリストにする
def get_components_data(root, component_profiles):
    data = []
    seen = set()

    # Engine Profileに登録されたComponentを取得
    for elem in _component_elements(root):
        identifier = (elem.text or "").strip()

        if not identifier or identifier in seen or len(elem):
            raise ValueError("Component識別子が不正です")

        seen.add(identifier)

        # 対応するComponent Profileの存在を確認
        if identifier not in component_profiles:
            raise ValueError(
                f"Component Profileが存在しません: {identifier}"
            )

        # 識別子からComponent Profileを取得
        profile = component_profiles[identifier]

        # コンポーネント名を取得
        name = profile.findtext("gml:name", namespaces=NS)
        if not name or not name.strip():
            raise ValueError(f"Component名が不正です: {identifier}")

        # Message Profileを取得
        messages = [
            parse_message_profile(message)
            for message in profile.findall("rois:MessageProfile", NS)
        ]
        if not messages:
            raise ValueError(f"Message Profileが存在しません: {identifier}")

        # Parameter Profileを取得
        parameters = [
            parse_parameter_profile(parameter)
            for parameter in profile.findall("rois:ParameterProfile", NS)
        ]

        # コンポーネント情報を格納
        data.append({
            "Identifier": identifier,
            "Name": name.strip(),
            "Message": messages,
            "Parameter": parameters
        })

    return data

# get_components_dataのnameだけとりだす
def get_component_names(root, component_profiles):
    return [
        item["Name"]
        for item in get_components_data(
            root, component_profiles
        )
    ]

