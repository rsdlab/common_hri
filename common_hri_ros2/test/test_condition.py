"""Condition共通処理の単体テスト（ROS2不要）。

common_hri_ros2/test に配置し、unittest discoverで実行する。
Generator / Parser / Propertiesを対象とし、API通信はテストしない。
"""
import sys
import unittest
from pathlib import Path
from unittest.mock import patch
import xml.etree.ElementTree as ET

# common_hri_ros2/test から script 内のソースを参照する。
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "script"))

import condition_parser as parser
from condition_generator import (
    ConditionError, FES_NS, UNR_NS, FW_NS, GML_NS, TEMPORAL,
    create_condition, component_condition, predicate, equal, AND, OR, NOT,
    sort_by, generate_condition_xml,
)
from condition_properties import get_available_properties, validate_condition_properties

NS = {"unr": UNR_NS, "fes": FES_NS, "fw": FW_NS, "gml": GML_NS}
PROFILE_NS = "https://www.omg.org/RoIS/20260801"
XSI_NS = "http://www.w3.org/2001/XMLSchema-instance"
TYPE_REF = "urn:x-rois:def:DataType:ATR::Integer"


def parsed(types, **kwargs):
    """生成側の辞書→XML→評価側の辞書。評価関数はXMLを受け取らない。"""
    return parser.parse_query(generate_condition_xml(create_condition([types], **kwargs)))


def result_field(name, ref=TYPE_REF):
    return (f'<rois:Results rois:name="{name}">'
            f'<rois:data_type_ref rois:code="{ref}"/></rois:Results>')


def message(name, kind, body=""):
    return (f'<rois:MessageProfile rois:name="{name}" xsi:type="rois:{kind}">'
            f'{body}</rois:MessageProfile>')


def profile(*messages):
    return (f'<rois:RoISComponentProfile xmlns:rois="{PROFILE_NS}" xmlns:xsi="{XSI_NS}">'
            + "".join(messages) + '</rois:RoISComponentProfile>')


class TestConditionGenerator(unittest.TestCase):
    def test_optional_clauses_and_empty_condition(self):
        self.assertEqual(generate_condition_xml(None), "")
        self.assertEqual(create_condition(["Component"]), {"types": ["Component"]})
        self.assertEqual(create_condition(["Component"], projection=None, selection=None,
                                          sorting=None), {"types": ["Component"]})
        root = ET.fromstring(generate_condition_xml(create_condition(["Component"])))
        self.assertEqual(root.tag, f"{{{UNR_NS}}}SearchCondition")
        node = root.find("unr:ComponentCondition", NS)
        self.assertIsNotNone(node)
        self.assertEqual(len(node), 0)

    def test_four_elements_and_xml_escaping(self):
        data = create_condition(["QueryResult"], projection=["Name", "Speed"],
                                selection=AND(equal("Name", " A<&B "), equal("Speed", 300)),
                                sorting=[sort_by("Speed", "DESC"), sort_by("Name")])
        root = ET.fromstring(generate_condition_xml(data))
        node = root.find("fw:ResultCondition", NS)
        self.assertEqual(node.get("type"), "QueryResult")
        self.assertEqual([child.tag for child in node],
                         [f"{{{FW_NS}}}Projection", f"{{{FES_NS}}}Filter", f"{{{FES_NS}}}SortBy"])
        self.assertEqual([e.text for e in node.findall(".//fw:PropertyName", NS)], ["Name", "Speed"])
        self.assertEqual([e.text for e in node.findall(".//fes:Literal", NS)], [" A<&B ", "300"])
        self.assertEqual([e.text for e in node.findall(".//fes:SortOrder", NS)], ["DESC", "ASC"])

    def test_group_ids_and_component_type(self):
        root = ET.fromstring(generate_condition_xml(create_condition(["EngineProfile"], components=[
            component_condition(equal("Name", "Move"), component_type="move1"),
            component_condition(equal("Name", "Approach")),
        ])))
        nodes = root.findall("unr:ComponentGroupCondition/unr:ComponentCondition", NS)
        self.assertEqual([n.get("id") for n in nodes], ["cond1", "cond2"])
        self.assertEqual(nodes[0].get("type"), "move1")
        self.assertEqual(nodes[0].get("mode"), "exclusive")

    def test_builder_copies_input(self):
        types = ["Component"]
        selection = equal("Name", "Move")
        child = component_condition(selection)
        selection["value"] = "Other"
        data = create_condition(types, components=[child])
        types[0] = "Event"
        child["selection"]["value"] = "Other"
        self.assertEqual(data["types"], ["Component"])
        self.assertEqual(data["components"][0]["selection"]["value"], "Move")

    def test_reject_invalid_condition_at_xml_generation(self):
        # 最新版では辞書生成時ではなく XML生成時に検証する。
        invalid = [
            {}, {"types": []}, {"types": "Component"}, {"types": ["X"]},
            {"types": ["Component", "Component"]},
            create_condition(["Component"], components=[]),
            create_condition(["Component"], components=[
                component_condition(id="duplicate"), component_condition(id="duplicate")]),
            create_condition(["Component"], typo="value"),
            create_condition(["Component"], mode="other"),
            create_condition(["EngineProfile"], components=[component_condition()],
                             group_types=["A"], aliases=["a", "b"]),
            create_condition(["Event"], projection=["event_type"]),
            create_condition(["Event"], sorting=[sort_by("event_type")]),
            create_condition(["QueryResult"], projection=["Name", "Name"]),
            create_condition(["Component"], sorting=[sort_by("Name", "wrong")]),
        ]
        invalid += [create_condition(["Component"], selection=s) for s in [
            predicate("Unknown", property="Name"), equal("", "Move"),
            AND(equal("Name", "Move")), OR(), NOT(None),
        ]]
        for data in invalid:
            with self.subTest(data=data), self.assertRaises(ConditionError):
                generate_condition_xml(data)


class TestConditionParser(unittest.TestCase):
    def setUp(self):
        self.rows = [
            {"Identifier": "move1", "Name": "Move", "Status": "READY", "Speed": 300},
            {"Identifier": "approach1", "Name": "Approach", "Status": "READY", "Speed": 100},
            {"Identifier": "move2", "Name": "Move", "Status": "ERROR", "Speed": 200},
        ]

    def test_parse_and_reuse_without_xml(self):
        self.assertIsNone(parser.parse_query(""))
        self.assertIsNone(parser.parse_query("  "))
        data = parsed("Component", selection=AND(equal("Name", "Move"), equal("Status", "READY")))
        self.assertEqual(data["selection"]["operator"], "And")
        # 解析済み辞書の使い回し中、XML解析を再実行しない。
        with patch.object(parser, "parse_query", side_effect=AssertionError("XML再解析")):
            self.assertEqual(parser.select_components(data, self.rows), ["move1"])
            self.assertEqual(parser.select_engine(data, "profile", self.rows), "profile")
            self.assertIsNone(parser.select_engine(data, "profile", self.rows[1:]))
            self.assertEqual(parser.select_components(None, self.rows),
                             ["move1", "approach1", "move2"])
            self.assertEqual(parser.select_engine(None, "profile", []), "profile")

    def test_evaluation_rejects_xml_and_generator_dictionary(self):
        for func, args in [
            (parser.select_engine, ("profile", self.rows)),
            (parser.select_components, (self.rows,)),
            (parser.apply_condition, (self.rows,)),
            (parser.event_matches, ({},)),
        ]:
            for invalid in ("", create_condition(["Component"])):
                with self.subTest(func=func.__name__, invalid=invalid), self.assertRaises(ConditionError):
                    func(invalid, *args)

    def test_component_selection_and_sorting(self):
        for selection, expected in [
            (None, ["move1", "approach1", "move2"]),
            (equal("Identifier", "move1"), ["move1"]),
            (equal("Name", "Move"), ["move1", "move2"]),
            (OR(equal("Name", "Approach"), NOT(equal("Status", "READY"))), ["approach1", "move2"]),
        ]:
            with self.subTest(selection=selection):
                self.assertEqual(parser.select_components(parsed("Component", selection=selection),
                                                         self.rows), expected)
        self.assertEqual(parser.select_components(parsed("Component", component_type="move1"),
                                                 self.rows), ["move1"])
        self.assertEqual(parser.select_components(parsed("Component", sorting=[sort_by("Speed", "DESC")]),
                                                 self.rows), ["move1", "move2", "approach1"])

    def test_group_all_requirements_and_component_set(self):
        components = [component_condition(equal("Name", n)) for n in ("Move", "Approach")]
        for field in ("components", "conditions"):
            with self.subTest(field=field):
                data = parsed("EngineProfile", **{field: components})
                self.assertEqual(parser.select_engine(data, "profile", self.rows), "profile")
                self.assertIsNone(parser.select_engine(data, "profile", self.rows[:1]))
                self.assertEqual(parser.select_components(data, self.rows),
                                 ["move1", "approach1", "move2"])

    def test_group_alias(self):
        data = parsed("EngineProfile", group_types=["RobotProfileId"], aliases=["a"],
                      selection=predicate("Within", property="a/Property/location", value="Floor_3"),
                      components=[component_condition(equal("Name", "Move"))])
        for floor, expected in (("Floor_3", "profile"), ("Floor_2", None)):
            with self.subTest(floor=floor):
                self.assertEqual(parser.select_engine(data, "profile", self.rows, group_data={
                    "a": {"Property": {"location": floor}}}), expected)
        with self.assertRaises(ConditionError):
            parser.select_engine(data, "profile", self.rows)

    def test_annex_f_input_forms(self):
        # 旧Python APIではなく、Parserが引き続き対応するRoIS XML構造。
        prefix = f'<unr:SearchCondition xmlns:unr="{UNR_NS}" xmlns:fes="{FES_NS}">'
        eq_xml = ('<fes:PropertyIsEqualTo><fes:ValueReference>Name</fes:ValueReference>'
                  '<fes:Literal>Move</fes:Literal></fes:PropertyIsEqualTo>')
        for body, expected in [
            ("<fes:filter/>", ["move1", "approach1", "move2"]),
            (eq_xml, ["move1", "move2"]),
        ]:
            xml = prefix + "<unr:ComponentCondition>" + body + "</unr:ComponentCondition></unr:SearchCondition>"
            self.assertEqual(parser.select_components(parser.parse_query(xml), self.rows), expected)

    def test_result_types_selection_sort_projection(self):
        for kind in ("ErrorDetail", "CommandResult", "QueryResult", "EventDetail"):
            with self.subTest(kind=kind):
                data = parsed(kind, projection=["Name", "Speed"], selection=equal("Name", "Move"),
                              sorting=[sort_by("Speed")])
                with patch.object(parser, "parse_query", side_effect=AssertionError("XML再解析")):
                    self.assertEqual(parser.apply_condition(data, self.rows, resource_type=kind),
                                     [{"Name": "Move", "Speed": 200}, {"Name": "Move", "Speed": 300}])
                other = "QueryResult" if kind != "QueryResult" else "ErrorDetail"
                self.assertEqual(parser.apply_condition(data, self.rows, resource_type=other), [])

    def test_event_filter(self):
        data = parsed("Event", selection=equal("event_type", "Completed"))
        with patch.object(parser, "parse_query", side_effect=AssertionError("XML再解析")):
            self.assertTrue(parser.event_matches(data, {"event_type": "Completed"}))
            self.assertFalse(parser.event_matches(data, {"event_type": "Detected"}))
            self.assertTrue(parser.event_matches(None, {}))

    def test_comparison_operators(self):
        for op, expected in [
            ("PropertyIsEqualTo", False), ("PropertyIsNotEqualTo", True),
            ("PropertyIsGreaterThan", True), ("PropertyIsGreaterThanOrEqualTo", True),
            ("PropertyIsLessThan", False), ("PropertyIsLessThanOrEqualTo", False),
        ]:
            with self.subTest(op=op):
                data = parsed("QueryResult", selection=predicate(op, property="Speed", value=200))
                self.assertEqual(bool(parser.apply_condition(data, self.rows[:1])), expected)
        # ネストした属性の取得と数値型への変換
        data = parsed("Component", selection=predicate("PropertyIsGreaterThan", property="Property/speed", value=300))
        rows = [{"Identifier": "a", "Property": {"speed": 500}}, {"Identifier": "b", "Property": {"speed": 200}}]
        self.assertEqual(parser.select_components(data, rows), ["a"])

    def test_other_comparisons(self):
        for selection, value, expected in [
            (predicate("PropertyIsLike", property="a", value="A*?"), "ABC", True),
            (predicate("PropertyIsBetween", property="a", lower=2, upper=4), 3, True),
            (predicate("PropertyIsBetween", property="a", lower=2, upper=4), 5, False),
            (predicate("PropertyIsNull", property="a"), None, True),
            (predicate("PropertyIsNil", property="a", nilReason="unknown"), {"nil": True, "nilReason": "unknown"}, True),
            (equal("a", "MOVE", matchCase=False, matchAction="One"), ["move", "Approach"], True),
            (equal("a", "MOVE", matchCase=False, matchAction="One"), ["move", "MOVE"], False),
            (equal("a", " A<&B "), " A<&B ", True),
            (equal("a", " A<&B "), "A<&B", False),
        ]:
            with self.subTest(selection=selection, value=value):
                self.assertEqual(bool(parser.apply_condition(parsed("QueryResult", selection=selection),
                                                            [{"a": value}])), expected)

    def test_resource_ids(self):
        data = parsed("QueryResult", selection=predicate("ResourceIds", conditions=[
            predicate("ResourceId", rid="move1"), predicate("ResourceId", rid="move2")]))
        self.assertEqual(parser.apply_condition(data, self.rows), [self.rows[0], self.rows[2]])

    def test_spatial_operators(self):
        envelope = {"type": "Envelope", "srsName": "map", "lower": [0, 0], "upper": [10, 10]}
        inside = {"type": "Point", "srsName": "map", "coordinates": [2, 3], "id": "p1"}
        for op, expected in [
            ("Within", True), ("Intersects", True), ("BBOX", True), ("Disjoint", False),
            ("Touches", False), ("Crosses", False), ("Equals", False), ("Contains", False), ("Overlaps", False),
        ]:
            with self.subTest(op=op):
                data = parsed("QueryResult", selection=predicate(op, property="location", geometry=envelope))
                self.assertEqual(bool(parser.apply_condition(data, [{"location": inside}])), expected)
        data = parsed("QueryResult", selection=predicate("Within", property="location", geometry=envelope))
        self.assertFalse(parser.apply_condition(data, [{"location": dict(inside, coordinates=[0, 3])}]))
        with self.assertRaises(ConditionError):
            parser.apply_condition(data, [{"location": dict(inside, srsName="other")}])

    def test_spatial_distance(self):
        target = {"type": "Point", "id": "p", "srsName": "map", "coordinates": [0, 0]}
        actual = {"type": "Point", "srsName": "map", "coordinates": [3, 4], "cartesian": True, "uom": "m"}
        for op, expected in [("DWithin", True), ("Beyond", False)]:
            with self.subTest(op=op):
                data = parsed("QueryResult", selection=predicate(op, property="location", geometry=target, distance=5, uom="m"))
                self.assertEqual(bool(parser.apply_condition(data, [{"location": actual}])), expected)
                with self.assertRaises(ConditionError):
                    parser.apply_condition(data, [{"location": dict(actual, cartesian=False)}])

    def test_temporal_operators(self):
        time = {"type": "TimePeriod", "id": "t", "begin": "2026-01-01T10:00:00Z", "end": "2026-01-01T12:00:00Z"}
        cases = {
            "After": ("13", "14"), "Before": ("08", "09"), "Begins": ("10", "11"),
            "BegunBy": ("10", "13"), "Ends": ("11", "12"), "EndedBy": ("09", "12"),
            "During": ("11", "11"), "TContains": ("09", "13"), "TEquals": ("10", "12"),
            "Meets": ("09", "10"), "MetBy": ("12", "13"), "TOverlaps": ("09", "11"),
            "OverlappedBy": ("11", "13"), "AnyInteracts": ("12", "13"),
        }
        self.assertEqual(set(cases), TEMPORAL)
        for op, (begin, end) in cases.items():
            with self.subTest(op=op):
                data = parsed("QueryResult", selection=predicate(op, property="time", time=time))
                actual = {"type": "TimePeriod", "begin": f"2026-01-01T{begin}:00:00Z", "end": f"2026-01-01T{end}:00:00Z"}
                self.assertTrue(parser.apply_condition(data, [{"time": actual}]))

    def test_bad_xml_and_missing_attribute(self):
        root = f'<unr:SearchCondition xmlns:unr="{UNR_NS}" xmlns:fes="{FES_NS}">'
        for xml in ("Move", "<bad>", "<!DOCTYPE foo><foo/>",
                    root + '<unr:ComponentCondition bad="x"/></unr:SearchCondition>',
                    root + '<unr:ComponentCondition mode="other"/></unr:SearchCondition>',
                    root + '<unr:ComponentGroupCondition/></unr:SearchCondition>',
                    root + '<unr:ComponentCondition><fes:Within/></unr:ComponentCondition></unr:SearchCondition>'):
            with self.subTest(xml=xml), self.assertRaises(ConditionError):
                parser.parse_query(xml)
        with self.assertRaises(ConditionError):
            parser.select_components(parsed("Component", selection=equal("missing", "x")), self.rows)

    def test_api_specific_clauses(self):
        projection = parsed("Component", projection=["Name"])
        for fn, args in [(parser.select_components, (self.rows,)), (parser.select_engine, ("profile", self.rows))]:
            with self.subTest(fn=fn.__name__), self.assertRaises(ConditionError):
                fn(projection, *args)
        with self.assertRaises(ConditionError):
            parser.select_engine(parsed("EngineProfile", sorting=[sort_by("Name")]), "profile", self.rows)


class TestConditionProperties(unittest.TestCase):
    def test_fixed_properties(self):
        for api in ("get_profile", "search", "bind_any"):
            with self.subTest(api=api):
                fields = get_available_properties(api)
                self.assertEqual(set(fields), {"Name", "Identifier", "Status"})
                self.assertEqual(fields["Status"]["data_type"], "Component_Status")
                self.assertEqual(fields["Name"]["data_type"], "String")
                self.assertEqual(set(fields["Name"]), {"name", "data_type_ref", "data_type", "description", "clauses"})
                self.assertEqual(fields["Name"]["clauses"],
                                 ["selection"] if api == "get_profile" else ["selection", "sorting"])
        self.assertEqual(set(get_available_properties("subscribe")), {"event_type", "expire"})

    def test_message_profile_lookup_and_type(self):
        # 同じメッセージ名で別種のProfileがあっても適切な種類だけ参照する。
        for api, kind in [
            ("query", "QueryMessageProfileType"), ("get_error_detail", "ErrorDetailMessageProfileType"),
            ("get_command_result", "CommandResultMessageProfileType"), ("get_event_detail", "EventDetailMessageProfileType"),
            ("get_command_result", "CommandMessageProfileType"), ("get_event_detail", "EventMessageProfileType"),
        ]:
            with self.subTest(api=api, kind=kind):
                xml = profile(message("specific", kind, result_field("detail")),
                              message("other", kind, result_field("wrong")))
                fields = get_available_properties(api, profile=ET.fromstring(xml), message_name="specific")
                self.assertEqual(set(fields), {"detail"})
                self.assertEqual(fields["detail"]["data_type_ref"], TYPE_REF)
                self.assertEqual(fields["detail"]["clauses"], ["projection", "selection", "sorting"])

    def test_command_result_priority_and_zero_results(self):
        xml = profile(message("move", "CommandMessageProfileType", result_field("old")),
                      message("move", "CommandResultMessageProfileType", result_field("actual")),
                      message("stop", "CommandResultMessageProfileType"))
        self.assertEqual(list(get_available_properties("get_command_result", profile=xml, message_name="move")), ["actual"])
        self.assertEqual(get_available_properties("get_command_result", profile=xml, message_name="stop"), {})
        with self.assertRaises(ConditionError):
            get_available_properties("get_command_result", profile=xml, message_name="missing")

    def test_invalid_message_profiles(self):
        m = message("q", "QueryMessageProfileType", result_field("x"))
        for xml in [profile(m, m),
                    profile(message("q", "QueryMessageProfileType", result_field("x") * 2)),
                    profile(message("q", "QueryMessageProfileType", '<rois:Results rois:name="x"/>')),
                    profile(message("q", "CommandMessageProfileType", result_field("x")))]:
            with self.subTest(xml=xml), self.assertRaises(ConditionError):
                get_available_properties("query", profile=xml, message_name="q")
        with self.assertRaises(ConditionError):
            get_available_properties("query", profile=profile(m))

    def test_validate_fixed_interfaces(self):
        validate_condition_properties("get_profile", None)
        validate_condition_properties("get_profile", create_condition(["EngineProfile"], components=[
            component_condition(equal("Name", name)) for name in ("Move", "Approach")]))
        for api in ("search", "bind_any"):
            validate_condition_properties(api, create_condition(["Component"], selection=equal("Status", "READY")))
        validate_condition_properties("subscribe", create_condition(["Event"], selection=equal("event_type", "Completed")))
        for data in [
            create_condition(["Component"]), create_condition(["EngineProfile"], selection=equal("unknown", 1)),
            create_condition(["EngineProfile"], projection=["Name"]),
            create_condition(["EngineProfile"], sorting=[sort_by("Name")]),
        ]:
            with self.subTest(data=data), self.assertRaises(ConditionError):
                validate_condition_properties("get_profile", data)
        with self.assertRaises(ConditionError):
            validate_condition_properties("unknown", None)

    def test_validate_message_result_fields(self):
        xml = profile(message("q", "QueryMessageProfileType", result_field("value")))
        good = create_condition(["QueryResult"], projection=["value"], selection=equal("value", 3),
                                sorting=[sort_by("value")])
        validate_condition_properties("query", good, profile=xml, message_name="q")
        for wrong in [
            create_condition(["QueryResult"], projection=["missing"]),
            create_condition(["QueryResult"], selection=equal("missing", 1)),
            create_condition(["QueryResult"], sorting=[sort_by("missing")]),
        ]:
            with self.subTest(wrong=wrong), self.assertRaises(ConditionError):
                validate_condition_properties("query", wrong, profile=xml, message_name="q")


if __name__ == "__main__":
    unittest.main()
