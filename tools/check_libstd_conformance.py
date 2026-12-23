#!/usr/bin/env python3
"""Read-only validation of the JSON-compatible C++23 freestanding YAML ledger.

This checks declared evidence, not C++ semantics. No dependencies, downloads or
implicit compilation. --release-1.0 requires every mandatory record, in every
profile, to be verified with the oldest supported AVR GCC: a record which needs a
newer compiler (minimum_avr_gcc) blocks the release. Extensions never contribute to
mandatory coverage.
"""
import argparse
from collections import Counter
from datetime import date
import json
from pathlib import Path, PurePosixPath
import re
import sys

DEFAULT_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_LEDGER = Path('libstd/conformance/cxx23-freestanding.yml')
STATUSES = ('missing', 'partial', 'implemented', 'verified')
PROFILES = ('minimal', 'full', 'both')
FIELDS = {'id', 'header', 'entity', 'status', 'profile', 'feature_test_macro',
          'source_paths', 'test_paths', 'notes', 'normative_reference'}
BASELINE_URL = 'https://raw.githubusercontent.com/cplusplus/draft/n4950/source/lib-intro.tex'
PAPER_URL = 'https://www.open-std.org/jtc1/sc22/wg21/docs/papers/2022/p1642r11.html'
# The oldest AVR GCC of tools/avr_toolchains.json: the compiler a release is measured against
AVR_GCC_FLOOR = '16.1'


def version(text):
    """'17' or '17.1' as a comparable tuple."""
    return tuple(int(part) for part in text.split('.')) + (0,) * (2 - len(text.split('.')))


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f'duplicate JSON key: {key}')
        result[key] = value
    return result


def read_ledger(path):
    return json.loads(path.read_text(encoding='utf-8'), object_pairs_hook=unique_object,
                      parse_constant=lambda value: (_ for _ in ()).throw(ValueError(f'invalid JSON constant: {value}')))


def nonempty(value):
    return isinstance(value, str) and bool(value.strip())


def iso_date(value):
    try:
        return isinstance(value, str) and date.fromisoformat(value).isoformat() == value
    except ValueError:
        return False


def mandatory_coverage(items):
    """Map each well-formed (header, entity) of the records to the profiles it covers."""
    coverage = {}
    for item in items:
        if not isinstance(item, dict):
            continue
        header, entity, profile = (item.get(k) for k in ('header', 'entity', 'profile'))
        if isinstance(header, str) and isinstance(entity, str) and isinstance(profile, str) and profile in PROFILES:
            coverage.setdefault((header, entity), set()).update({'minimal', 'full'} if profile == 'both' else {profile})
    return coverage


def validate(data, root):
    """Return all schema/evidence errors; never mutate the ledger or evidence."""
    errors = []

    def check(ok, label, message):
        if not ok:
            errors.append(f'{label}: {message}')
        return ok

    def keys(value, expected, label):
        if not check(isinstance(value, dict), label, 'expected an object'):
            return False
        check(set(value) == expected, label,
              f'fields differ: missing={sorted(expected - set(value))}, unknown={sorted(set(value) - expected)}')
        return True

    if not keys(data, {'schema_version', 'metadata', 'mandatory', 'extensions'}, 'ledger'):
        return errors
    check(type(data.get('schema_version')) is int and data['schema_version'] == 1,
          'ledger', 'schema_version must be 1')
    meta = data.get('metadata')
    if keys(meta, {'standard', 'baseline', 'baseline_url', 'paper', 'paper_url',
                   'freeze_date', 'inventory_policy', 'defect_reports', 'excluded_changes'}, 'metadata'):
        for name, value in [('standard', 'C++23'), ('baseline', 'N4950'),
                            ('baseline_url', BASELINE_URL), ('paper', 'P1642R11'),
                            ('paper_url', PAPER_URL), ('freeze_date', '2026-07-22')]:
            check(meta.get(name) == value, 'metadata', f'{name} must be {value}')
        for name in ('inventory_policy', 'excluded_changes'):
            check(nonempty(meta.get(name)), 'metadata', f'{name} must be nonempty text')
    ids, entities, records = set(), {}, []
    for collection in ('mandatory', 'extensions'):
        items = data.get(collection)
        if not check(isinstance(items, list), collection, 'expected a list'):
            continue
        if collection == 'mandatory':
            check(bool(items), collection, 'must not be empty')
        for index, item in enumerate(items):
            label = f'{collection}[{index}]'
            if isinstance(item, dict) and nonempty(item.get('id')):
                label = item['id']
            # Optional: api_matrix, the status of each group of members of a class, and minimum_avr_gcc, the oldest
            # AVR GCC with which the entity meets its contract when the supported floor does not
            optional = {name for name in ('api_matrix', 'minimum_avr_gcc') if isinstance(item, dict) and name in item}
            if not keys(item, FIELDS | optional, label):
                continue
            records.append(item)
            ident = item.get('id')
            prefix = 'fs.' if collection == 'mandatory' else 'ext.'
            check(isinstance(ident, str) and ident.startswith(prefix), label, f'{collection} ids start with {prefix}')
            if check(isinstance(ident, str) and re.fullmatch(r'[a-z][a-z0-9]*(?:[.-][a-z0-9]+)*', ident),
                     label, 'invalid stable id'):
                check(ident not in ids, label, 'duplicate id')
                ids.add(ident)
            header, entity, profile = (item.get(k) for k in ('header', 'entity', 'profile'))
            good_header = check(isinstance(header, str) and re.fullmatch(r'<[a-z][a-z0-9_]*>', header), label, 'invalid header')
            good_entity = check(nonempty(entity) and entity == entity.strip(), label, 'entity must be nonempty, trimmed text')
            good_profile = check(isinstance(profile, str) and profile in PROFILES, label, f'profile must be one of {PROFILES}')
            if good_header and good_entity and good_profile:
                key = (header, entity)
                covered = {'minimal', 'full'} if profile == 'both' else {profile}
                previous = entities.setdefault(key, set())
                check(not previous.intersection(covered), label, 'duplicate entity/profile (including overlap with both or extensions)')
                previous.update(covered)
            status = item.get('status')
            check(isinstance(status, str) and status in STATUSES, label, f'status must be one of {STATUSES}')
            if 'minimum_avr_gcc' in optional:
                minimum = item['minimum_avr_gcc']
                if check(isinstance(minimum, str) and re.fullmatch(r'[1-9][0-9]*(?:\.[0-9]+)?', minimum) is not None,
                         label, 'minimum_avr_gcc must be a version such as "17" or "17.1"'):
                    check(version(minimum) > version(AVR_GCC_FLOOR), label,
                          f'minimum_avr_gcc must be above the supported floor {AVR_GCC_FLOOR}: omit it otherwise')
            if 'api_matrix' in optional:
                matrix = item['api_matrix']
                if check(isinstance(matrix, dict) and bool(matrix) and all(nonempty(k) for k in matrix)
                         and all(isinstance(v, str) and v in STATUSES for v in matrix.values()),
                         label, f'api_matrix must map member groups to one of {STATUSES}'):
                    check(status != 'verified' or set(matrix.values()) == {'verified'},
                          label, 'verified requires every api_matrix group to be verified')
            notes = item.get('notes')
            check(nonempty(notes), label, 'notes must be nonempty text')
            macro = item.get('feature_test_macro')
            if macro is None:
                check(isinstance(notes, str) and 'No feature-test macro:' in notes
                      and bool(notes.partition('No feature-test macro:')[2].strip()),
                      label, 'absent macro needs an explicit "No feature-test macro:" justification in notes')
            elif keys(macro, {'name', 'value'}, label + '.feature_test_macro'):
                check(isinstance(macro.get('name'), str) and re.fullmatch(r'__cpp_lib_[a-z0-9_]+', macro['name']),
                      label, 'invalid feature-test macro name')
                check(type(macro.get('value')) is int and 190001 <= macro['value'] <= 202612 and 1 <= macro['value'] % 100 <= 12,
                      label, 'feature-test macro requires its normative YYYYMM integer value')
            reference = item.get('normative_reference')
            if keys(reference, {'document', 'section', 'url'}, label + '.normative_reference'):
                for field in ('document', 'section', 'url'):
                    check(nonempty(reference.get(field)), label, f'normative {field} must be nonempty text')
                check(isinstance(reference.get('url'), str) and reference['url'].startswith('https://'), label, 'normative URL must use https')
            for field in ('source_paths', 'test_paths'):
                paths = item.get(field)
                if not check(isinstance(paths, list), label, f'{field} must be a list'):
                    continue
                seen_paths = set()
                for path in paths:
                    if not check(nonempty(path), label, f'{field}: path must be nonempty text'):
                        continue
                    check(path not in seen_paths, label, f'{field}: duplicate path {path}')
                    seen_paths.add(path)
                    pure = PurePosixPath(path)
                    if not check(not pure.is_absolute() and '..' not in pure.parts and '\\' not in path and str(pure) == path,
                                 label, f'{field}: path must be a normalized repository-relative path: {path}'):
                        continue
                    try:
                        resolved = (root / path).resolve()
                        inside = root.resolve() in resolved.parents  # Path.is_relative_to needs Python 3.9
                        check(inside and resolved.is_file(), label, f'{field}: missing file or outside repository: {path}')
                    except (OSError, RuntimeError, ValueError) as exc:
                        errors.append(f'{label}: {field}: invalid path {path}: {exc}')
                if status == 'verified':
                    check(bool(paths), label, f'verified requires nonempty {field}')
    # Freestanding obligations hold in both profiles: one profile cannot go unrecorded.
    mandatory = data.get('mandatory')
    if isinstance(mandatory, list):
        for (header, entity), covered in mandatory_coverage(mandatory).items():
            missing = {'minimal', 'full'} - covered
            check(not missing, f'{header} {entity}', f'mandatory entity has no record for profile: {", ".join(sorted(missing))}')
    if isinstance(meta, dict):
        reports = meta.get('defect_reports')
        if check(isinstance(reports, list) and bool(reports), 'metadata', 'defect_reports must be a nonempty list'):
            report_ids = set()
            for i, report in enumerate(reports):
                label = f'metadata.defect_reports[{i}]'
                if not keys(report, {'id', 'adopted', 'url', 'effect', 'affected_ids'}, label):
                    continue
                ident = report.get('id')
                if check(nonempty(ident), label, 'id must be nonempty text'):
                    check(ident not in report_ids, label, 'duplicate defect report')
                    report_ids.add(ident)
                adopted = report.get('adopted')
                if check(iso_date(adopted), label, 'adopted must be an ISO date'):
                    check(adopted <= '2026-07-22', label, 'adopted after freeze date')
                for field in ('url', 'effect'):
                    check(nonempty(report.get(field)), label, f'{field} must be nonempty text')
                check(isinstance(report.get('url'), str) and report['url'].startswith('https://'), label, 'URL must use https')
                affected = report.get('affected_ids')
                if check(isinstance(affected, list) and bool(affected), label, 'affected_ids must be a nonempty list'):
                    seen = set()
                    for target in affected:
                        if check(isinstance(target, str), label, 'affected id must be text'):
                            check(target in ids, label, f'unknown affected id: {target}')
                            check(target not in seen, label, f'duplicate affected id: {target}')
                            seen.add(target)
    return errors


def summarize(data):
    lines = []
    for collection in ('mandatory', 'extensions'):
        items = data[collection]
        lines.append(f'{collection}: {len(items)} records')
        # Expand both for reporting only: one obligation remains one record in the total.
        for header in sorted({item['header'] for item in items}):
            for profile in ('minimal', 'full'):
                counts = Counter(item['status'] for item in items if item['header'] == header and item['profile'] in (profile, 'both'))
                if counts:
                    total = sum(counts.values())
                    lines.append(f'  {header} / {profile}: ' + ', '.join(f'{s}={counts[s]}' for s in STATUSES)
                                 + f'; verified={counts["verified"]}/{total} ({100 * counts["verified"] / total:.1f}%)')
        verified = sum(item['status'] == 'verified' for item in items)
        lines.append(f'  {collection} verified: {verified}/{len(items)}'
                     + (f' ({100 * verified / len(items):.1f}%)' if items else ' (n/a)'))
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=DEFAULT_ROOT)
    parser.add_argument('--ledger', type=Path, help='absolute path or path relative to --root')
    # The self-test never reads the ledger: it must not stand in for the release gate.
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--self-test', action='store_true')
    mode.add_argument('--release-1.0', dest='release', action='store_true')
    args = parser.parse_args(argv)
    if args.self_test:
        # No repository bytecode or fixtures are written by this command.
        import subprocess
        return subprocess.call([sys.executable, '-B', str(Path(__file__).with_name('test_libstd_conformance.py'))])
    root = args.root
    path = args.ledger or DEFAULT_LEDGER
    try:
        root = root.resolve()
        if not path.is_absolute():
            path = root / path
        if not root.is_dir():
            raise ValueError(f'repository root is not a directory: {root}')
        data = read_ledger(path)
        errors = validate(data, root)
    except (OSError, ValueError, RecursionError) as exc:
        print(f'{path}: {exc}', file=sys.stderr)
        return 1
    if errors:
        for error in errors:
            print(error, file=sys.stderr)
        return 1
    print(summarize(data))
    if args.release:
        blockers = sorted((item for item in data['mandatory'] if item['status'] != 'verified' or 'minimum_avr_gcc' in item),
                          key=lambda item: item['id'])
        for item in blockers:
            reason = (item['status'] if item['status'] != 'verified' else
                      f'needs AVR GCC {item["minimum_avr_gcc"]}, the supported floor is {AVR_GCC_FLOOR}')
            print(f'release-1.0 blocked: {item["id"]} {item["header"]} {item["entity"]} [{item["profile"]}]: {reason}', file=sys.stderr)
        if blockers:
            print(f'release-1.0: {len(blockers)} mandatory obligations are not verified with AVR GCC {AVR_GCC_FLOOR}', file=sys.stderr)
            return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
