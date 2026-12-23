"""get_profile の単体テスト。

common_hri_ros2/test に配置する。ROS2のPythonモジュールと生成済み
rois_env_ros2.srv は必要だが、Node生成・ROS通信・ロボット起動は不要。
実機のhri.xmlやComponent Profileには依存しない。
"""
import importlib.util
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import MethodType, SimpleNamespace
from unittest.mock import Mock, call, patch
import xml.etree.ElementTree as ET

PACKAGE_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE_DIR / "script"))

import profile_manager as pm
import Mainengine_ros2 as engine_module
from rois_env_ros2.srv import GetProfile
from condition_generator import (
    ConditionError, create_condition, component_condition, equal, AND,
    sort_by, generate_condition_xml,
)
from condition_parser import parse_query


def load_service_app():
    """同じワークスペース内のService Appソースを読み込む。"""
    for workspace in PACKAGE_DIR.parents:
        repo = workspace / "src" / "rois_env" / "rois_env_ros2"
        if repo.is_dir():
            matches = sorted(repo.rglob("service_app_ros2.py"))
            if len(matches) != 1:
                raise RuntimeError(f"service_app_ros2.py を一意に特定できません: {matches}")
            spec = importlib.util.spec_from_file_location("service_app_under_test", matches[0])
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            return module
    raise RuntimeError("同じcolconワークスペースの src/rois_env/rois_env_ros2 が必要です")


BASE = "urn:x-rois:def:RoISComponent:rsdlab::"
MOVE = BASE + "Move"
APPROACH = BASE + "Approach"
ENGINE_ID = "urn:x-rois:def:RoISEngine:rsdlab::test_hri"
TYPE_BASE = "urn:x-rois:def:DataType:rsdlab::"


def engine_condition(selection=None, **kwargs):
    return create_condition(["EngineProfile"], selection=selection, **kwargs)


def group_condition(names):
    # Service Appの空リスト時と同様に、条件なしの場合はNoneとする。
    if not names:
        return None
    return engine_condition(components=[component_condition(equal("Name", name)) for name in names])


def make_engine_profile(directory):
    path = directory / "hri.xml"
    path.write_text(
        f'<rois:RoISEngineProfile xmlns:rois="{pm.ROIS_NS}" xmlns:gml="{pm.GML_NS}">'
        f'<gml:identifier>{ENGINE_ID}</gml:identifier><gml:name>TestEngine</gml:name>'
        f'<rois:RoISComponent>{MOVE}</rois:RoISComponent>'
        f'<rois:RoISComponent>{APPROACH}</rois:RoISComponent>'
        '</rois:RoISEngineProfile>', encoding="utf-8")
    return path


def parameter_xml(tag, name, data_type, *, default=None, description=None):
    attrs = f'rois:name="{name}"'
    if default is not None:
        attrs += f' rois:default_value="{default}"'
    if description is not None:
        attrs += f' rois:description="{description}"'
    return (f'<rois:{tag} {attrs}>'
            f'<rois:data_type_ref rois:code="{TYPE_BASE}{data_type}"/>'
            f'</rois:{tag}>')


def make_component_profile(directory, name, identifier, filename=None):
    path = directory / (filename or f"{name}.xml")
    # 最新版ではMessageProfileが必須。実物のProfileに依存しない検証用定義。
    messages = (
        '<rois:MessageProfile xsi:type="rois:CommandMessageProfileType" rois:name="start"/>'
        '<rois:MessageProfile xsi:type="rois:QueryMessageProfileType" rois:name="component_status">'
        + parameter_xml("Results", "status", "Component_Status")
        + '</rois:MessageProfile>'
    )
    if name == "Move":
        messages += (
            '<rois:MessageProfile xsi:type="rois:CommandMessageProfileType" '
            'rois:name="configure" rois:timeout="5">'
            + parameter_xml("Arguments", "speed", "Integer")
            + '</rois:MessageProfile>'
        )
        parameters = (
            parameter_xml("ParameterProfile", "line", "Float64Array")
            + parameter_xml("ParameterProfile", "time", "Integer", default="0", description="時間")
        )
    else:
        parameters = parameter_xml("ParameterProfile", "approach_command", "String")
    path.write_text(
        f'<rois:RoISComponentProfile xmlns:rois="{pm.ROIS_NS}" xmlns:gml="{pm.GML_NS}" '
        f'xmlns:xsi="{pm.XSI_NS}">'
        f'<gml:identifier>{identifier}</gml:identifier><gml:name>{name}</gml:name>'
        + messages + parameters + '</rois:RoISComponentProfile>', encoding="utf-8")
    return path


class TestProfileManager(unittest.TestCase):
    """Profileの読み込みとMessage・Parameterを含む属性取得を検証する。"""
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.directory = Path(directory.name)
        self.path = make_engine_profile(self.directory)
        self.component_dir = self.directory / "component_profiles"
        self.component_dir.mkdir()
        make_component_profile(self.component_dir, "Move", MOVE)
        make_component_profile(self.component_dir, "Approach", APPROACH)

    def test_load_profiles_and_components(self):
        engine = pm.load_engine_profile(self.path)
        profiles = pm.load_component_profiles(self.component_dir)
        self.assertEqual(engine.findtext("gml:identifier", namespaces=pm.NS), ENGINE_ID)
        self.assertEqual(engine.findtext("gml:name", namespaces=pm.NS), "TestEngine")
        self.assertEqual(set(profiles), {MOVE, APPROACH})
        rows = pm.get_components_data(engine, profiles)
        self.assertEqual([(row["Identifier"], row["Name"]) for row in rows],
                         [(MOVE, "Move"), (APPROACH, "Approach")])
        self.assertEqual(pm.get_component_names(engine, profiles), ["Move", "Approach"])

    def test_missing_profile(self):
        engine = pm.load_engine_profile(self.path)
        profiles = pm.load_component_profiles(self.component_dir)
        del profiles[APPROACH]
        with self.assertRaises(ValueError):
            pm.get_components_data(engine, profiles)

    def test_duplicate_component_identifier(self):
        make_component_profile(self.component_dir, "Duplicate", MOVE)
        with self.assertRaises(ValueError):
            pm.load_component_profiles(self.component_dir)

    def test_invalid_engine_root(self):
        for xml in ("<InvalidProfile/>", f'<rois:HRIEngineProfile xmlns:rois="{pm.ROIS_NS}"/>'):
            with self.subTest(xml=xml):
                self.path.write_text(xml, encoding="utf-8")
                with self.assertRaises(ValueError):
                    pm.load_engine_profile(self.path)

    def test_message_profiles(self):
        engine = pm.load_engine_profile(self.path)
        profiles = pm.load_component_profiles(self.component_dir)
        rows = pm.get_components_data(engine, profiles)
        messages = {message["Name"]: message for message in rows[0]["Message"]}
        self.assertEqual(messages["start"]["Type"], "rois:CommandMessageProfileType")
        self.assertEqual(messages["start"]["Arguments"], [])
        self.assertEqual(messages["start"]["Results"], [])
        self.assertIsNone(messages["start"]["Timeout"])
        query = messages["component_status"]
        self.assertEqual(query["Type"], "rois:QueryMessageProfileType")
        self.assertEqual(query["Results"][0]["Name"], "status")
        self.assertEqual(query["Results"][0]["DataTypeRef"], TYPE_BASE + "Component_Status")
        command = messages["configure"]
        self.assertEqual(command["Arguments"][0]["Name"], "speed")
        self.assertEqual(command["Arguments"][0]["DataTypeRef"], TYPE_BASE + "Integer")
        self.assertEqual(command["Timeout"], 5)

    def test_parameter_profiles(self):
        engine = pm.load_engine_profile(self.path)
        profiles = pm.load_component_profiles(self.component_dir)
        rows = pm.get_components_data(engine, profiles)
        params = {param["Name"]: param for param in rows[0]["Parameter"]}
        self.assertEqual(params["line"]["DataTypeRef"], TYPE_BASE + "Float64Array")
        self.assertIsNone(params["line"]["DefaultValue"])
        self.assertEqual(params["time"]["DefaultValue"], "0")
        self.assertEqual(params["time"]["Description"], "時間")
        self.assertEqual(rows[1]["Parameter"][0]["Name"], "approach_command")

    def test_missing_message_profile(self):
        engine = pm.load_engine_profile(self.path)
        profiles = pm.load_component_profiles(self.component_dir)
        for message in profiles[MOVE].findall("rois:MessageProfile", pm.NS):
            profiles[MOVE].remove(message)
        with self.assertRaisesRegex(ValueError, "Message Profileが存在しません"):
            pm.get_components_data(engine, profiles)

    def test_invalid_message_profile(self):
        for xml in [
            f'<rois:MessageProfile xmlns:rois="{pm.ROIS_NS}" xmlns:xsi="{pm.XSI_NS}" rois:name="q"/>',
            f'<rois:MessageProfile xmlns:rois="{pm.ROIS_NS}" xmlns:xsi="{pm.XSI_NS}" xsi:type="rois:QueryMessageProfileType"/>',
            f'<rois:MessageProfile xmlns:rois="{pm.ROIS_NS}" xmlns:xsi="{pm.XSI_NS}" xsi:type="rois:CommandMessageProfileType" rois:name="start" rois:timeout="invalid"/>',
        ]:
            with self.subTest(xml=xml), self.assertRaises(ValueError):
                pm.parse_message_profile(ET.fromstring(xml))

    def test_invalid_parameter_profile(self):
        for body in [
            '<rois:ParameterProfile rois:name="x"/>',
            '<rois:ParameterProfile><rois:data_type_ref rois:code="type"/></rois:ParameterProfile>',
            '<rois:ParameterProfile rois:name="x"><rois:data_type_ref/></rois:ParameterProfile>',
        ]:
            with self.subTest(body=body), self.assertRaises(ValueError):
                node = ET.fromstring(f'<root xmlns:rois="{pm.ROIS_NS}">{body}</root>')[0]
                pm.parse_parameter_profile(node)


class TestEngineGetProfile(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        root = pm.load_engine_profile(make_engine_profile(Path(directory.name)))
        # Nodeを生成せず、get_profileが必要とする属性と外部処理だけモック化する。
        self.engine = SimpleNamespace(
            ENGINE_RECEIVABLE=True,
            engine_profile=root,
            components_data=[
                {"Identifier": MOVE, "Name": "Move"},
                {"Identifier": APPROACH, "Name": "Approach"},
            ],
            get_logger=Mock(return_value=Mock()),
            _response_code=engine_module.EngineService._response_code,
            _condition_uses_status=engine_module.EngineService._condition_uses_status,
            component_status=Mock(),
        )
        self.engine._get_profile_components_data = MethodType(
            engine_module.EngineService._get_profile_components_data, self.engine)
        self.states = {"Move": "READY", "Approach": "ERROR"}
        self.engine.component_status.side_effect = lambda name: SimpleNamespace(status=self.states[name])
        self.original_profile = ET.tostring(root, encoding="unicode")

    def request(self, condition=None, *, xml=None):
        request = GetProfile.Request()
        request.condition = generate_condition_xml(condition) if xml is None else xml
        response = engine_module.EngineService.get_profile(self.engine, request, GetProfile.Response())
        # どの条件でも元のプロファイル・コンポーネント情報は変更しない。
        self.assertEqual(ET.tostring(self.engine.engine_profile, encoding="unicode"), self.original_profile)
        self.assertTrue(all("Status" not in row for row in self.engine.components_data))
        return response

    def assert_ok_full_profile(self, response):
        self.assertEqual(response.returncode_t, "OK")
        self.assertEqual(response.profile, self.original_profile)
        root = ET.fromstring(response.profile)
        self.assertEqual([e.text for e in root.findall("rois:RoISComponent", pm.NS)], [MOVE, APPROACH])

    def assert_error_empty_profile(self, response, code):
        self.assertEqual(response.returncode_t, code)
        self.assertEqual(response.profile, "")

    def test_no_condition_or_static_attributes(self):
        for condition in (None, engine_condition(), engine_condition(equal("Name", "Move")),
                          engine_condition(equal("Identifier", MOVE)),
                          engine_condition(component_type=MOVE)):
            with self.subTest(condition=condition):
                self.assert_ok_full_profile(self.request(condition))
        self.engine.component_status.assert_not_called()

    def test_group_requires_every_component_and_returns_full_profile(self):
        self.assert_ok_full_profile(self.request(group_condition(["Move", "Approach"])))
        self.assert_error_empty_profile(self.request(group_condition(["Move", "Leave"])), "ERROR")
        self.engine.component_status.assert_not_called()

    def test_no_match(self):
        self.assert_error_empty_profile(self.request(engine_condition(equal("Name", "Leave"))), "ERROR")
        self.engine.component_status.assert_not_called()

    def test_status_is_fetched_only_when_required_and_refreshed(self):
        # "Status"というLiteralは状態属性の参照ではない。
        self.assert_error_empty_profile(self.request(engine_condition(equal("Name", "Status"))), "ERROR")
        self.engine.component_status.assert_not_called()
        data = engine_condition(AND(equal("Name", "Move"), equal("Status", "READY")))
        self.assert_ok_full_profile(self.request(data))
        self.assertEqual(self.engine.component_status.call_args_list, [call("Move"), call("Approach")])
        self.states["Move"] = "ERROR"
        self.assert_error_empty_profile(self.request(data), "ERROR")
        self.assertEqual(self.engine.component_status.call_count, 4)

    def test_status_inside_group_and_xml_parsed_once(self):
        data = engine_condition(components=[
            component_condition(equal("Name", "Move")),
            component_condition(AND(equal("Name", "Approach"), equal("Status", "ERROR"))),
        ])
        with patch.object(engine_module, "parse_query", wraps=parse_query) as parse:
            self.assert_ok_full_profile(self.request(data))
            parse.assert_called_once()
        self.assertEqual(self.engine.component_status.call_args_list, [call("Move"), call("Approach")])

    def test_status_failure_returns_error(self):
        data = engine_condition(equal("Status", "READY"))
        for invalid in (TimeoutError("status timeout"), SimpleNamespace(status=""), SimpleNamespace()):
            with self.subTest(invalid=invalid):
                self.engine.component_status.reset_mock(side_effect=True)
                if isinstance(invalid, Exception):
                    self.engine.component_status.side_effect = invalid
                else:
                    self.engine.component_status.return_value = invalid
                self.assert_error_empty_profile(self.request(data), "ERROR")

    def test_invalid_conditions_do_not_query_status(self):
        self.assert_error_empty_profile(self.request(xml="<bad>"), "BAD_PARAMETER")
        for data in [
            create_condition(["QueryResult"], selection=equal("Status", "READY")),
            engine_condition(equal("Status", "READY"), projection=["Name"]),
            engine_condition(equal("Status", "READY"), sorting=[sort_by("Name")]),
            engine_condition(equal("unknown", "value")),
        ]:
            with self.subTest(data=data):
                self.assert_error_empty_profile(self.request(data), "BAD_PARAMETER")
        self.engine.component_status.assert_not_called()

    def test_disconnected(self):
        self.engine.ENGINE_RECEIVABLE = False
        with patch.object(engine_module, "parse_query", wraps=parse_query) as parse:
            self.assert_error_empty_profile(self.request(engine_condition(equal("Status", "READY"))), "ERROR")
            parse.assert_not_called()
        self.engine.component_status.assert_not_called()


class TestServiceAppGetProfile(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module = load_service_app()

    def setUp(self):
        self.response = GetProfile.Response()
        self.response.returncode_t = "OK"
        self.response.profile = "<EngineProfile/>"
        self.app = SimpleNamespace(get_profile_client=object(), _call=Mock(return_value=self.response))

    def invoke(self, condition=None):
        return self.module.ROIS_METHOD.get_profile(self.app, condition)

    def sent_request(self):
        self.app._call.assert_called_once()
        client, request = self.app._call.call_args.args
        self.assertIs(client, self.app.get_profile_client)
        self.assertIsInstance(request, GetProfile.Request)
        return request

    def test_empty_list_sends_empty_condition(self):
        self.assertIs(self.invoke(group_condition([])), self.response)
        self.assertEqual(self.sent_request().condition, "")

    def test_group_condition_to_xml(self):
        self.assertIs(self.invoke(group_condition(["Move", "Approach"])), self.response)
        condition = parse_query(self.sent_request().condition)
        self.assertEqual(condition["kind"], "ComponentGroupCondition")
        self.assertEqual([item["selection"]["value"] for item in condition["components"]], ["Move", "Approach"])

    def test_status_condition_to_xml(self):
        self.invoke(engine_condition(AND(equal("Name", "Move"), equal("Status", "READY"))))
        condition = parse_query(self.sent_request().condition)
        self.assertEqual(condition["selection"]["operator"], "And")
        self.assertEqual(condition["selection"]["conditions"][1]["property"], "Status")

    def test_invalid_conditions_are_not_sent(self):
        for data in [
            create_condition(["Component"]), engine_condition(equal("unknown", "value")),
            engine_condition(components=[]), engine_condition(projection=["Name"]),
        ]:
            with self.subTest(data=data), self.assertRaises(ConditionError):
                self.invoke(data)
        self.app._call.assert_not_called()

    def test_return_code_and_profile_are_preserved(self):
        self.response.returncode_t = "ERROR"
        self.response.profile = ""
        response = self.invoke(group_condition(["Leave"]))
        self.assertIs(response, self.response)
        self.assertEqual(response.returncode_t, "ERROR")
        self.assertEqual(response.profile, "")


if __name__ == "__main__":
    unittest.main()
