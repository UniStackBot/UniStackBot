#!/usr/bin/env python3
"""Check the hand-written C++ sources under one directory or a six-repository src/."""
import argparse
from collections import Counter
from pathlib import Path
import re

SUFFIXES = {'.h', '.hh', '.hpp', '.c', '.cc', '.cpp', '.cxx'}
EXCLUDED = (
    'ruckig/include/', 'ruckig/src/', 'protocol/test/oracle_startouch/',
    'protocol/test/oracle_unitree_demo/', 'trac_ik_solver/vendor/',
    'analytic_piper/piper_ikfast.cpp', 'analytic_piper/ikfast.h',
)
# Keep line offsets when hiding literals. The delimiter of a raw string is user-defined.
LITERAL = re.compile(r'''(?P<raw>R"(?P<tag>[^\s()\\]{0,16})\(.*?\)(?P=tag)")'''
                     r'''|(?P<comment>//[^\n]*|/\*.*?\*/)'''
                     r"""|"(?:\\.|[^"\\])*"|(?<!\w)'(?:\\.|[^'\n\\])+'""", re.S)


def sources(root):
    for path in sorted(root.rglob('*')):
        if not path.is_file() or path.suffix not in SUFFIXES:
            continue
        if set(path.relative_to(root).parts) & {'.git', 'build', 'install', 'log'}:
            continue
        if not any('/' + item in path.as_posix() for item in EXCLUDED):
            yield path


def masked(text):
    raw_lines = set()
    docs = set()
    line, offset = 1, 0

    def hide(match):
        nonlocal line, offset
        line += text.count('\n', offset, match.start())
        offset = match.start()
        value = match.group()
        if match['raw']:
            raw_lines.update(range(line + 1, line + 1 + value.count('\n')))
        if match['comment'] and value.startswith('///'):
            docs.add(line)
        return re.sub('[^\n]', ' ', value)

    return LITERAL.sub(hide, text), raw_lines, docs


# Strip balanced initializers before checking a declaration. Commas inside
# templates, calls and aggregate values do not delimit declarators.
NESTED = re.compile(r'\([^()]*\)|\{[^{}]*\}|<[^<>;]*>')
DECL = re.compile(
    r'^(?:(?:const|static|constexpr|mutable|volatile|inline|unsigned|signed|long)\s+)*'
    r'(?!(?:return|throw|case|using|delete|else|goto)\b)[\w:]+@?'
    r'\s+[*& ]*\w+\s*(?:\[[^]]*\])?\s*(?:@|=[^,;]*)?\s*,\s*[*& ]*\w+.*;$')
ALLMAN = re.compile(
    r'(?:\)\s*(?:(?:const|override|final|noexcept)\s*)*(?:->\s*[\w:<>*& ]+)?'
    r'|\b(?:else|do|try)|\b(?:class|enum|namespace)\b[^;{}()=]*'
    r'|\bstruct\s*(?:[\w:]+\s*)?(?:final\s*)?(?::[^;{}()=]*)?'
    r'|(?:^|[=(, ])\[[^\]]*\]\s*(?:mutable)?|(?:case\s+.+?|default):)\s*\{')
CONTROL = re.compile(r'\b(if(?:\s+constexpr)?|for|while|switch)\s*\(|\b(else|do)\b')


def check(text):
    code, raw, docs = masked(text)
    if not text.endswith('\n') or text.endswith('\n\n') or text.endswith('\r\n'):
        yield max(1, len(text.splitlines())), 'EOF'
    for num in sorted(docs):
        yield num, 'DOC_COMMENT'
    # Blank preprocessor directives but keep their multi-line replacement bodies.
    code = re.sub(r'^[ \t]*#.*$', lambda m: ' ' * len(m.group()), code, flags=re.M)
    pairs, stack = {}, []
    for token in re.finditer(r'[(){}]', code):
        if token.group() in '({':
            stack.append(token.start())
        elif stack:
            pairs[stack.pop()] = token.start()
    skip = set()
    tails = set()
    for match in CONTROL.finditer(code):
        kind = match[1] or match[2]
        if match.start() in tails:
            continue
        end = match.end()
        if match[1]:
            if end - 1 not in pairs:
                continue
            end = pairs[end - 1] + 1
            if kind == 'for':
                skip.update(i for i in range(match.end(), end) if code[i] == ';')
        body = re.compile(r'[\s\\]*').match(code, end).end()
        if kind == 'else' and re.compile(r'if\b').match(code, body):
            continue
        num = code.count('\n', 0, match.start()) + 1
        if code[body:body+1] != '{':
            yield num, 'BRACES'
            continue
        if kind == 'do' and body in pairs:
            tails.add(re.compile(r'[\s\\]*').match(code, pairs[body] + 1).end())
        if kind == 'switch' and body in pairs:
            # A nested switch must not supply its parent's default.
            i = body + 1
            while i < pairs[body]:
                if re.compile(r'\bdefault\s*:').match(code, i):
                    break
                i = pairs[i]+1 if code[i] == '{' and i in pairs else i+1
            else:
                yield num, 'DEFAULT'
    offset = 0
    for num, (source, line) in enumerate(zip(text.split('\n'), code.split('\n')), 1):
        if num not in raw and re.match(r'^\t* ', source) and not (
                re.match(r'^\t* \*', source) and not line.strip()):
            yield num, 'INDENT'
        statement = line.strip().rstrip('\\').strip()
        if ALLMAN.search(statement):
            yield num, 'ALLMAN'
        if sum(offset+i not in skip for i, c in enumerate(line) if c == ';') > 1:
            yield num, 'STATEMENTS'
        flat = statement
        while True:
            reduced = NESTED.sub('@', flat)
            if reduced == flat:
                break
            flat = reduced
        if ',' in flat and DECL.match(flat):
            yield num, 'DECLARATIONS'
        offset += len(line) + 1


# Keep CLI wire/text protocols and the logger's own failure sink intact.
LOG_EXEMPT = {
    'ulog/ulog.hpp',
    'tools/fk_tool.cpp',
    'tools/qualify_algorithm_plugin.cpp',
    'fixtures/real_udp_loopback/board.cpp',
}
PRODUCTION_LOG = re.compile(
    r'\bfprintf\s*\(\s*stderr\b|\b(?:printf\s*\(|std::cerr\b)'
    r'|\bRCLCPP_(?:DEBUG|INFO|WARN|ERROR|FATAL)\w*\s*\(')


def check_logging(path, text):
    if (set(path.parts) & {'test', 'tests', 'bench'} or
            path.name.startswith(('test_', 'bench_')) or
            any(('/' + path.as_posix()).endswith('/' + item) for item in LOG_EXEMPT)):
        return
    code, _, _ = masked(text)
    for match in PRODUCTION_LOG.finditer(code):
        yield code.count('\n', 0, match.start()) + 1, 'PRODUCTION_LOG'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', nargs='?', type=Path, default=Path(__file__).resolve().parents[2])
    root = parser.parse_args().directory.resolve()
    if not root.is_dir():
        parser.error(f'not a directory: {root}')
    counts = Counter()
    files = 0
    for path in sources(root):
        files += 1
        text = path.read_bytes().decode('utf-8')
        for line, rule in (*check(text), *check_logging(path.relative_to(root), text)):
            counts[rule] += 1
            print(f'{path.relative_to(root)}:{line}: {rule}')
    print(f'files={files} violations={sum(counts.values())} {dict(sorted(counts.items()))}')
    return int(bool(counts))


if __name__ == '__main__':
    raise SystemExit(main())
