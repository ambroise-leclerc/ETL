#!/usr/bin/env python3
"""Keeps the constructs which a type profile would reject in the files where they are already accepted.

The library headers and runtime may use reinterpret_cast, const_cast and inline assembler only in the files listed
in tools/unsafe_constructs.json, and only as often as listed there. A new use, or a removed one, fails the check
until the list is updated, so that each change of that surface is reviewed. See docs/safety.md.

Not seen: C-style casts, and the casts hidden in the register macros of avr-libc.

usage: check_unsafe_constructs.py [--update]
"""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BASELINE = ROOT / 'tools' / 'unsafe_constructs.json'
SCANNED = ('include', 'libstd/include/c++', 'libstd/src')
PATTERNS = {
    'reinterpret_cast': re.compile(r'\breinterpret_cast\b'),
    'const_cast': re.compile(r'\bconst_cast\b'),
    'asm': re.compile(r'\b(?:asm|__asm__|__asm)\b(?=\s*(?:\(|(?:volatile|__volatile__|__volatile|inline|__inline__|__inline|goto)\b))'),
}
# Comments and literals, which may name a construct without using it. A quote after a digit or a letter is a digit
# separator, not the start of a character literal
PREFIX = r'(?<![0-9A-Za-z_])(?:u8|u|U|L)?'
IGNORED = re.compile('|'.join((
    r'//[^\n]*',
    r'/\*.*?\*/',
    PREFIX + r'R"(?P<delimiter>[^ ()\\\n]*)\(.*?\)(?P=delimiter)"',
    r'"(?:\\.|[^"\\\n])*"',
    PREFIX + r"'(?:\\.|[^'\\\n])+'",
)), re.S)


def count(text):
    # As the compiler does first: a backslash at the end of a line joins it to the next one
    code = IGNORED.sub(' ', re.sub(r'\\[ \t]*\r?\n', '', text))
    return {name: n for name, pattern in PATTERNS.items() if (n := len(pattern.findall(code)))}


def scan(root=ROOT):
    found = {}
    for directory in SCANNED:
        for path in sorted((root / directory).rglob('*')):
            if path.is_file() and (counts := count(path.read_text(encoding='utf-8', errors='replace'))):
                found[path.relative_to(root).as_posix()] = counts
    return found


def differences(expected, found):
    for path in sorted(expected.keys() | found.keys()):
        for name in PATTERNS:
            before, now = expected.get(path, {}).get(name, 0), found.get(path, {}).get(name, 0)
            if before != now:
                yield f'{path}: {name} used {now} times, {before} listed'


def self_test():
    sample = '''auto *p = reinterpret_cast<int *>(a); // reinterpret_cast
const char *s = "const_cast";
asm volatile("nop");
'''
    assert count(sample) == {'reinterpret_cast': 1, 'asm': 1}, count(sample)
    # A quote in a character literal does not open a string, and digit separators do not open a character literal
    assert count('''char q = '"'; const_cast<int &>(x); f("");''') == {'const_cast': 1}
    assert count("int n = 1'000; const_cast<int &>(x); int m = 2'000;") == {'const_cast': 1}
    assert count('''auto s = R"x(" const_cast ")x"; auto t = u8R"(asm("x"))";''') == {}
    assert count('asm inline ("nop"); asm __volatile ("nop"); __asm__("nop");') == {'asm': 3}
    assert count('// a comment which goes on \\\nconst_cast') == {}
    assert count('reinterpret_\\\ncast<int *>(p)') == {'reinterpret_cast': 1}
    assert list(differences({}, {'f': {'asm': 1}})) == ['f: asm used 1 times, 0 listed']


def main(argv):
    self_test()
    found = scan()
    if argv == ['--update']:
        BASELINE.write_text(json.dumps(found, indent=2) + '\n', encoding='utf-8')
        return 0
    if argv:
        print(__doc__, file=sys.stderr)
        return 2
    problems = list(differences(json.loads(BASELINE.read_text(encoding='utf-8')), found))
    for problem in problems:
        print(problem)
    if problems:
        print('Update with tools/check_unsafe_constructs.py --update once the change is reviewed (docs/safety.md).')
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
