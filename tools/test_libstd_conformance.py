#!/usr/bin/env python3
"""Validator fixtures and frozen inventory guards; all writes stay in TemporaryDirectory."""
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

sys.dont_write_bytecode = True
import check_libstd_conformance as checker

ROOT = Path(__file__).resolve().parent.parent
FIXTURES = Path(__file__).with_name('check_libstd_conformance_fixtures')

# Reviewed N4950 inventory identity, by header. Status/evidence may progress
# without changing these guards. Intentional scope edits must update this map
# after reviewing the normative synopsis, aliases and hidden friends.
INVENTORY = {
    '<algorithm>': (1, 'e187e2275f28ec22ea9840f1317193545b07fdf681c30a538088426cb63e82df'),
    '<atomic>': (127, '070724de4c4ef280747e5fe6d92afb4dd8e148c271cb575707a347e055cf0b26'),
    '<bit>': (14, '65ef134e0fece253ac616e4b795d55398696d2fe5f7507f71ec9e5b4f126c97f'),
    '<cfloat>': (40, '311ccf4ec4b833402e627735c4064553fb01264f1cd83aaf5cc851e8d4706d8e'),
    '<climits>': (19, '3da5e9e34ddc7d97c3104d9f12e4fce17c40fcc870a6d24e29c0752baebe45c2'),
    '<compare>': (40, '5052db19538e367e799b0052105b991d0f5dafbcd0f42500b8abaac1146ae609'),
    '<concepts>': (32, 'e77a6503eb66a999708544cc71c1b1030a4d41e034eaf26d48d8e4de7c343e27'),
    '<coroutine>': (13, '40c9093f4649d15d4a566745ffb55e1b4b7fef59551eaeaee25587168d028c83'),
    '<cstdarg>': (5, '7fcd406dc39878cc6f00ec90f13e3667ddfdbb34e3a5935161ca010672751917'),
    '<cstddef>': (19, '83dfd24a16480e70e8e26fa53c6a62f3a41744beb55f5f28fcbb61774ac2a68c'),
    '<cstdint>': (89, '755ae73ee017e52eb7011212680daf6c38c5ba3c1e6e6b1630ef4b16f5c39513'),
    '<cstdlib>': (8, 'c8afdb88fed9d53dd4ac25e8998f3eec51f148ff87861ffab7d590a49bf4f372'),
    '<exception>': (16, '4fcd709972af48b6fb12968f5aaaebe8fc4c7762c8eb33a39bcbbce6e4f7b34a'),
    '<functional>': (67, '76dddb8673aa812b9b55bbc0b6ebee96b96e9934a9c1225df6dc2ef3f1a3953a'),
    '<initializer_list>': (3, 'c7c61e3bf353ad2156128420ba2ec54dc6caca46a32dd59104bb5d53c5a2026c'),
    '<iterator>': (140, '193630831039987d8415b63a5cc598b2cec5ec2f044cb0ea983ee41cf5b1c8e4'),
    '<limits>': (25, '42e00203221fa5149376d72fb2ac4c3c2304ec293e1a8fd79f0a716887a42b34'),
    '<memory>': (63, '7e592de1af08dc188a6904287d77a1b63e3a5daf019f38ce31209ecd24fa58df'),
    '<new>': (17, '592ec3c3beea2f38f46c1d33bc7993052a749c72c7c9caa92037feffcd9afa2a'),
    '<ranges>': (263, 'ac35d2f3078250c520980d560b5b48ef2a49210db9170d178acc4729e7857299'),
    '<ratio>': (37, 'c5e8e9250b30be294178778b5cb5dc761a4d9fee8533952e376941f4d4b9d783'),
    '<source_location>': (1, 'bbbae1e78fbe57d3d2664e1df89a3b32dc671496a60614a8af3bfb5e9af8493f'),
    '<tuple>': (23, 'cf2a9450d8f9426cf0451532a1ed07ca559f6e0b588da9c7fd34a1683ce7d0d2'),
    '<type_traits>': (231, '624cff2cdd4fbb8cece4db7cd3e27c0d97b3e16a5484b4037bf8475ceedc97bc'),
    '<typeinfo>': (3, 'f1fdaf0a8c4c91aa2ac3123d2d916fd68fed20c39878bc92d2a1706fe48e0ae1'),
    '<utility>': (43, 'e30f5e6c980033ea732caec3fef419181f31d53d444cbe8c2f5b02a76a8a92ed'),
    '<version>': (1, 'b4bddc739852ea6bf6da6e61dbc781eb7e3cacfef2a8581a9f2d6f949e4643f9'),
}


class ConformanceTests(unittest.TestCase):
    def fixture(self, name='incomplete'):
        return checker.read_ledger(FIXTURES / (name + '.json'))

    def invoke(self, data, release=False, cwd=None, root=FIXTURES):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'ledger.yml'
            path.write_text(json.dumps(data), encoding='utf-8')
            return subprocess.run([sys.executable, '-B', str(Path(checker.__file__)),
                                   '--root', str(root), '--ledger', str(path)]
                                  + (['--release-1.0'] if release else []),
                                  cwd=cwd or tmp, text=True, capture_output=True)

    def test_positive_fixtures_and_release_gate(self):
        incomplete, verified = self.fixture(), self.fixture('verified')
        self.assertEqual(checker.validate(incomplete, FIXTURES), [])
        self.assertEqual(self.invoke(incomplete).returncode, 0)
        result = self.invoke(incomplete, release=True)
        self.assertEqual(result.returncode, 1)
        self.assertIn('fs.fixture.version', result.stderr)
        self.assertIn('[both]', result.stderr)
        for release in (False, True):
            result = self.invoke(verified, release=release)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('mandatory verified: 1/1 (100.0%)', result.stdout)
            self.assertIn('extensions verified: 0/1', result.stdout)

    def test_a_compiler_above_the_floor_blocks_the_release_only(self):
        data = self.fixture('verified')
        data['mandatory'][0]['minimum_avr_gcc'] = '16'
        self.assertEqual(checker.validate(data, FIXTURES), [])
        result = self.invoke(data)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('mandatory verified: 1/1 (100.0%)', result.stdout)
        result = self.invoke(data, release=True)
        self.assertEqual(result.returncode, 1)
        self.assertIn(f'needs AVR GCC 16, the supported floor is {checker.AVR_GCC_FLOOR}', result.stderr)
        # An extension never takes part in the release gate
        data = self.fixture('verified')
        data['extensions'][0]['minimum_avr_gcc'] = '15.2'
        self.assertEqual(self.invoke(data, release=True).returncode, 0)

    def test_minimum_compiler_must_be_a_version_above_the_floor(self):
        for value in (16, '', 'sixteen', '16.x', '16.1.0', '014', checker.AVR_GCC_FLOOR, '14', '13.4', None):
            data = self.fixture('verified')
            data['mandatory'][0]['minimum_avr_gcc'] = value
            self.assertIn('minimum_avr_gcc must be', '\n'.join(checker.validate(data, FIXTURES)), repr(value))
        for value in ('14.3', '15', '15.2', '16.1'):
            data = self.fixture('verified')
            data['mandatory'][0]['minimum_avr_gcc'] = value
            self.assertEqual(checker.validate(data, FIXTURES), [], value)

    def test_the_floor_is_the_oldest_pinned_toolchain(self):
        toolchains = json.loads((ROOT / 'tools' / 'avr_toolchains.json').read_text(encoding='utf-8'))
        # '14.2' from a name such as modern-avr-14.2.0
        versions = ['.'.join(toolchain['name'].rsplit('-', 1)[1].split('.')[:2]) for toolchain in toolchains]
        self.assertEqual(checker.AVR_GCC_FLOOR, min(versions, key=checker.version))

    def test_required_obligations_in_each_profile_block_release(self):
        for profile in ('minimal', 'full'):
            data = self.fixture('verified')
            entry = data['mandatory'][0]
            entry['profile'] = 'minimal'
            data['mandatory'].append(dict(entry, id='fs.fixture.full', profile='full'))
            next(i for i in data['mandatory'] if i['profile'] == profile)['status'] = 'implemented'
            self.assertEqual(self.invoke(data).returncode, 0)
            self.assertEqual(self.invoke(data, release=True).returncode, 1)

    def test_mandatory_entity_must_cover_both_profiles(self):
        for profile, missing in (('minimal', 'full'), ('full', 'minimal')):
            data = self.fixture('verified')
            data['mandatory'][0]['profile'] = profile
            for release in (False, True):
                result = self.invoke(data, release=release)
                self.assertEqual(result.returncode, 1)
                self.assertIn(f'no record for profile: {missing}', result.stderr)

    def test_schema_and_evidence_negative_fixtures(self):
        changes = [
            ('unknown status', lambda d: d['mandatory'][0].update(status='supported'), 'status'),
            ('invalid profile', lambda d: d['mandatory'][0].update(profile='hosted'), 'profile'),
            ('missing field', lambda d: d['mandatory'][0].pop('entity'), 'fields differ'),
            ('unknown field', lambda d: d['mandatory'][0].update(extra=True), 'fields differ'),
            ('wrong type', lambda d: d['mandatory'][0].update(source_paths='source.txt'), 'source_paths'),
            ('invalid id', lambda d: d['mandatory'][0].update(id='unstable id'), 'stable id'),
            ('extension prefix', lambda d: d['mandatory'][0].update(id='ext.misplaced'), 'ids start with fs.'),
            ('mandatory prefix', lambda d: d['extensions'].append(dict(d['mandatory'][0], id='fs.misplaced', entity='other')), 'ids start with ext.'),
            ('duplicate id', lambda d: d['extensions'].append(copy.deepcopy(d['mandatory'][0])), 'duplicate id'),
            ('duplicate entity/profile', lambda d: d['extensions'].append(dict(d['mandatory'][0], id='ext.other')), 'duplicate entity/profile'),
            ('overlap with both', lambda d: d['extensions'].append(dict(d['mandatory'][0], id='ext.other', profile='full')), 'duplicate entity/profile'),
            ('missing file', lambda d: d['mandatory'][0].update(source_paths=['absent']), 'missing file'),
            ('directory', lambda d: d['mandatory'][0].update(source_paths=['.']), 'missing file'),
            ('external traversal', lambda d: d['mandatory'][0].update(source_paths=['../CMakeLists.txt']), 'repository-relative'),
            ('absolute file', lambda d: d['mandatory'][0].update(source_paths=[str(ROOT / 'CMakeLists.txt')]), 'repository-relative'),
            ('false verification', lambda d: d['mandatory'][0].update(status='verified'), 'verified requires nonempty'),
            ('macro absent without reason', lambda d: d['mandatory'][0].update(notes='Verified.'), 'absent macro'),
            ('macro justification empty', lambda d: d['mandatory'][0].update(notes='No feature-test macro: '), 'absent macro'),
            ('macro value absent', lambda d: d['mandatory'][0].update(feature_test_macro={'name': '__cpp_lib_ranges'}), 'normative YYYYMM'),
            ('macro type', lambda d: d['mandatory'][0].update(feature_test_macro='__cpp_lib_ranges'), 'expected an object'),
            ('macro name', lambda d: d['mandatory'][0].update(feature_test_macro={'name': 'ranges', 'value': 202302}), 'macro name'),
            ('bad macro value', lambda d: d['mandatory'][0].update(feature_test_macro={'name': '__cpp_lib_ranges', 'value': True}), 'normative YYYYMM'),
            ('bad reference', lambda d: d['mandatory'][0].update(normative_reference={}), 'normative'),
            ('duplicate path', lambda d: d['mandatory'][0].update(source_paths=['source.txt', 'source.txt']), 'duplicate path'),
            ('bad baseline', lambda d: d['metadata'].update(baseline='latest'), 'baseline must'),
            ('bad freeze', lambda d: d['metadata'].update(freeze_date='2027-01-01'), 'freeze_date must'),
            ('future DR', lambda d: d['metadata']['defect_reports'][0].update(adopted='2026-07-23'), 'after freeze'),
            ('invalid DR date', lambda d: d['metadata']['defect_reports'][0].update(adopted='2023-02-30'), 'ISO date'),
            ('dangling DR', lambda d: d['metadata']['defect_reports'][0].update(affected_ids=['fs.absent']), 'unknown affected id'),
            ('empty api matrix', lambda d: d['mandatory'][0].update(api_matrix={}), 'api_matrix must map'),
            ('api matrix status', lambda d: d['mandatory'][0].update(api_matrix={'access': 'done'}), 'api_matrix must map'),
            ('api matrix gap', lambda d: d['mandatory'][0].update(status='verified', api_matrix={'access': 'partial'}),
             'every api_matrix group'),
            ('empty mandatory', lambda d: d.update(mandatory=[]), 'must not be empty'),
        ]
        for name, change, diagnostic in changes:
            with self.subTest(name=name):
                data = self.fixture()
                change(data)
                errors = checker.validate(data, FIXTURES)
                self.assertTrue(any(diagnostic in e for e in errors), errors)
                result = self.invoke(data)
                self.assertEqual(result.returncode, 1, result.stderr)
                self.assertNotIn('Traceback', result.stderr)

    def test_arbitrary_json_types_have_diagnostics_not_tracebacks(self):
        for value in (None, [], {}, False, 1, 'text'):
            with self.subTest(value=value):
                self.assertTrue(checker.validate(value, FIXTURES))
        data = self.fixture()
        for field in checker.FIELDS:
            for value in (None, [], {}, False, 1):
                with self.subTest(field=field, value=value):
                    mutated = copy.deepcopy(data)
                    mutated['mandatory'][0][field] = value
                    # Some empty fields/null macro are valid for missing entries;
                    # this test checks totality, not rejection of those cases.
                    checker.validate(mutated, FIXTURES)

    def test_reject_duplicate_keys_and_invalid_json(self):
        with self.assertRaisesRegex(ValueError, 'duplicate JSON key'):
            checker.read_ledger(FIXTURES / 'duplicate-key.json')
        for text in ('{"a": {"name": 1, "name": 2}}', '{', '{"x": NaN}'):
            with tempfile.TemporaryDirectory() as tmp:
                path = Path(tmp) / 'bad.json'
                path.write_text(text)
                with self.assertRaises(ValueError):
                    checker.read_ledger(path)
                result = subprocess.run([sys.executable, '-B', checker.__file__, '--ledger', str(path)], capture_output=True, text=True)
                self.assertEqual(result.returncode, 1)
                self.assertNotIn('Traceback', result.stderr)

    def test_self_test_cannot_replace_the_release_gate(self):
        result = subprocess.run([sys.executable, '-B', checker.__file__, '--self-test', '--release-1.0'],
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 2)
        self.assertIn('not allowed with', result.stderr)

    def test_external_symlink_is_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / 'root'
            root.mkdir()
            outside = Path(tmp) / 'outside.txt'
            outside.write_text('outside')
            (root / 'escape.txt').symlink_to(outside)
            data = self.fixture()
            data['mandatory'][0]['source_paths'] = ['escape.txt']
            self.assertTrue(any('outside repository' in e for e in checker.validate(data, root)))

    def test_separate_profile_records_and_macro_verified_fixture(self):
        data = self.fixture('verified')
        entry = data['mandatory'][0]
        entry.update(profile='minimal', feature_test_macro={'name': '__cpp_lib_ranges', 'value': 202302})
        data['mandatory'].append(dict(entry, id='fs.fixture.full', profile='full'))
        self.assertEqual(checker.validate(data, FIXTURES), [])
        self.assertEqual(self.invoke(data, release=True).returncode, 0)
        entry['test_paths'] = []
        self.assertIn('verified requires nonempty test_paths', '\n'.join(checker.validate(data, FIXTURES)))

    def test_deterministic_summary_and_read_only_from_other_directory(self):
        data = self.fixture('verified')
        before = {p: p.read_bytes() for p in FIXTURES.iterdir() if p.is_file()}
        first = self.invoke(data)
        data['extensions'].reverse()
        second = self.invoke(data)
        self.assertEqual(first.stdout, second.stdout)
        self.assertEqual(before, {p: p.read_bytes() for p in before})
        self.assertIn('<version> / minimal:', first.stdout)
        self.assertIn('<version> / full:', first.stdout)
        with tempfile.TemporaryDirectory() as tmp:
            result = subprocess.run([sys.executable, '-B', checker.__file__], cwd=tmp, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_frozen_mandatory_inventory(self):
        data = checker.read_ledger(ROOT / checker.DEFAULT_LEDGER)
        self.assertEqual(checker.validate(data, ROOT), [])
        groups = {}
        for item in data['mandatory']:
            groups.setdefault(item['header'], []).append([item['id'], item['entity'], item['profile'], item['feature_test_macro']])
        actual = {h: (len(rows), hashlib.sha256(json.dumps(sorted(rows), sort_keys=True).encode()).hexdigest()) for h, rows in groups.items()}
        self.assertEqual(actual, INVENTORY, 'Review N4950 inventory changes before updating the coverage guards')
        entities = {(i['header'], i['entity']) for i in data['mandatory']}
        for pair in [('<algorithm>', 'ranges::in_out_result'), ('<ranges>', 'ranges::keys_view'),
                     ('<ranges>', 'ranges::enumerate_view'), ('<iterator>', 'reverse_iterator hidden friend iter_swap'),
                     ('<atomic>', 'atomic<bool>'), ('<cstdlib>', '_Exit')]:
            self.assertIn(pair, entities)
        for hosted in ('<array>', '<string_view>', '<vector>', '<string>', '<random>', '<thread>'):
            self.assertNotIn(hosted, groups)


if __name__ == '__main__':
    unittest.main(verbosity=2)
