import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import profile_manager as pm
from condition_parser import select_components, select_engine, ConditionError

BASE = 'urn:x-rois:def:RoISComponent:rsdlab::'
MOVE = BASE + 'Move'
APPROACH = BASE + 'Approach'
PACKAGE_DIR = Path(__file__).resolve().parent.parent


def condition(body='<fes:filter/>', type_=''):
    return (f'<unr:SearchCondition xmlns:unr="http://www.irc.atr.jp/std/unr/0.1" '
            f'xmlns:fes="http://www.opengis.net/fes/2.0"><unr:ComponentCondition '
            f'id="cond1" type="{type_}" mode="exclusive">{body}'
            '</unr:ComponentCondition></unr:SearchCondition>')


def equal(path, value, op='PropertyIsEqualTo'):
    return (f'<fes:{op}><fes:ValueReference>{path}</fes:ValueReference>'
            f'<fes:Literal>{value}</fes:Literal></fes:{op}>')


class Tests(unittest.TestCase):
    def setUp(self):
        # 本番のhri.xmlとは独立した、MoveとApproachの検証用Engine Profileを作成する
        # 未作成のComponent Profileに影響されず、検索ロジックを検証する
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / 'hri.xml'
        self.path.write_text(
            f'<rois:RoISEngineProfile xmlns:rois="{pm.ROIS_NS}" xmlns:gml="{pm.GML_NS}">'
            '<gml:identifier>urn:x-rois:def:RoISEngine:rsdlab::test_hri</gml:identifier>'
            '<gml:name>TestEngine</gml:name>'
            f'<rois:RoISComponent>{MOVE}</rois:RoISComponent>'
            f'<rois:RoISComponent>{APPROACH}</rois:RoISComponent>'
            '</rois:RoISEngineProfile>', encoding='utf-8')
        self.root = pm.load_engine_profile(self.path)
        self.profiles = pm.load_component_profiles(PACKAGE_DIR / 'component_profiles')
        self.data = pm.get_components_data(self.root, self.profiles)

    # K-02: Profileの読み込みと属性情報の取得
    def test_load_profiles(self):
        self.assertEqual(self.root.findtext('gml:name', namespaces=pm.NS), 'TestEngine')
        self.assertIn(MOVE, self.profiles)
        self.assertIn(APPROACH, self.profiles)
        self.assertEqual([item['Identifier'] for item in self.data], [MOVE, APPROACH])
        self.assertEqual(pm.get_component_names(self.root, self.profiles), ['Move', 'Approach'])

    def test_message_profiles(self):
        messages = {m['Name']: m for m in self.data[0]['Message']}
        self.assertEqual(messages['start']['Type'], 'rois:CommandMessageProfileType')
        self.assertEqual(messages['start']['Arguments'], [])
        self.assertIsNone(messages['start']['Timeout'])
        query = messages['component_status']
        self.assertEqual(query['Type'], 'rois:QueryMessageProfileType')
        self.assertEqual(query['Results'][0]['Name'], 'status')
        self.assertEqual(query['Results'][0]['DataTypeRef'],
                         'urn:x-rois:def:DataType:rsdlab::Component_Status')

    def test_parameter_profiles(self):
        params = {p['Name']: p for p in self.data[0]['Parameter']}
        self.assertEqual(params['line']['DataTypeRef'], 'urn:x-rois:def:DataType:rsdlab::Float64Array')
        self.assertEqual(params['time']['DefaultValue'], '0')
        self.assertEqual(self.data[1]['Parameter'][0]['Name'], 'approach_command')

    def test_missing_component_profile(self):
        # Engineが参照するComponent Profileが存在しない場合はエラー
        with self.assertRaisesRegex(ValueError, 'Component Profileが存在しません'):
            pm.get_components_data(self.root, {MOVE: self.profiles[MOVE]})

    def test_legacy(self):
        # 旧形式のEngine Profileは受け付けない
        self.path.write_text(f'<r:HRIEngineProfile xmlns:r="{pm.ROIS_NS}"/>', encoding='utf-8')
        with self.assertRaises(ValueError):
            pm.load_engine_profile(self.path)

    # K-08: Component検索・条件解析
    def test_empty(self):
        self.assertEqual(select_components('', self.data), [MOVE, APPROACH])
        self.assertEqual(select_components(condition(), self.data), [MOVE, APPROACH])

    def test_type(self):
        self.assertEqual(select_components(condition(type_=MOVE), self.data), [MOVE])

    def test_identifier(self):
        self.assertEqual(select_components(condition(equal('Identifier', MOVE)), self.data), [MOVE])

    def test_name(self):
        self.assertEqual(select_components(condition(equal('Name', 'Move')), self.data), [MOVE])

    def test_or(self):
        body = '<fes:Or>' + equal('Identifier', MOVE) + equal('Identifier', APPROACH) + '</fes:Or>'
        self.assertEqual(select_components(condition(body), self.data), [MOVE, APPROACH])

    def test_numeric_and_not(self):
        data = [{'Identifier': 'a', 'Property': {'speed': 500}},
                {'Identifier': 'b', 'Property': {'speed': 200}}]
        body = ('<fes:And>' + equal('Property/speed', '300', 'PropertyIsGreaterThan')
                + '<fes:Not>' + equal('Identifier', 'b') + '</fes:Not></fes:And>')
        self.assertEqual(select_components(condition(body), data), ['a'])

    def test_missing_attribute(self):
        with self.assertRaises(ConditionError):
            select_components(condition(equal('UnknownAttribute', 'Move')), self.data)

    def test_invalid(self):
        for invalid in ['Move', '<bad/>', condition('<fes:Within/>'),
                        condition().replace('exclusive', 'other'),
                        condition().replace('ComponentCondition', 'ComponentGroupCondition')]:
            with self.subTest(invalid=invalid), self.assertRaises(ConditionError):
                select_components(invalid, self.data)

    def test_no_match(self):
        self.assertEqual(select_components(condition(type_=BASE + 'Leave'), self.data), [])

    # K-08: Engine選択（Componentを絞り込まずProfile全体を返す）
    def test_select_engine_empty(self):
        for query in ('', condition()):
            with self.subTest(query=query):
                self.assertIs(select_engine(query, self.root, self.data), self.root)

    def test_select_engine_full_profile(self):
        original = ET.tostring(self.root, encoding='unicode')
        for identifier in (MOVE, APPROACH):
            with self.subTest(identifier=identifier):
                result = select_engine(condition(type_=identifier), self.root, self.data)
                self.assertIsNotNone(result)
                self.assertEqual(ET.tostring(result, encoding='unicode'), original)
                self.assertEqual(pm.get_component_names(result, self.profiles), ['Move', 'Approach'])
        self.assertEqual(ET.tostring(self.root, encoding='unicode'), original)

    def test_select_engine_no_match(self):
        self.assertIsNone(select_engine(condition(type_=BASE + 'Leave'), self.root, self.data))

    def test_select_engine_invalid(self):
        with self.assertRaises(ConditionError):
            select_engine('Move', self.root, self.data)


if __name__ == '__main__':
    unittest.main()
