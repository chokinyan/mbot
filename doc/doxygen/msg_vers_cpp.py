#!/usr/bin/env python3
"""Filtre Doxygen : montre un fichier .msg sous la forme de la structure C++ équivalente.

Doxygen ne connaît pas les .msg. Les commentaires du fichier deviennent la documentation :
  - lignes « # » du début : description du message ;
  - « # » en fin de ligne : description du champ ;
  - autres lignes « # » : notes, ajoutées au champ qui suit.
"""
import re
import sys
from pathlib import Path

TYPES = {'bool': 'bool', 'float32': 'float', 'float64': 'double', 'string': 'std::string'}


def cpp_type(name):
    match = re.fullmatch(r'(\w+(?:/\w+)?)(?:\[(\d*)\])?', name)
    base, size = match[1], match[2]
    if '/' in base:
        base = base.replace('/', '::msg::')
    else:
        base = TYPES.get(base, base + '_t')
    if size is None:
        return base
    return f'std::array<{base}, {size}>' if size else f'std::vector<{base}>'


def main(path):
    head, notes, out = [], [], []
    opened = False
    for line in path.read_text(encoding='utf-8').splitlines():
        code, _, comment = (part.strip() for part in line.partition('#'))
        if not code:
            if comment:
                (notes if opened else head).append(comment)
            out.append('')
            continue
        kind, name = code.split(None, 1)
        text = ' '.join(notes + [comment]).strip()
        notes = []
        if name == 'header':
            text = text or 'Heure de la mesure et repère.'
        constant = re.fullmatch(r'(\w+)\s*=\s*(.+)', name)
        if constant:
            text = text or f'Constante, vaut {constant[2]}.'
            field = f'static constexpr {cpp_type(kind)} {constant[1]} = {constant[2]};'
        else:
            field = f'{cpp_type(kind)} {name};'
        if text:
            field += f' ///< {text}'
        if not opened:  # tout sur la même ligne, pour garder les numéros de ligne du .msg
            opened = True
            title = head[0] if head else f'Message {path.stem}.'
            details = f' @details {" ".join(head[1:])}' if head[1:] else ''
            field = (f'/** @file {path.name} @brief Message {path.stem}. */ '
                     '/** @brief Nos types de messages ROS, montrés sous forme de structures C++. */ '
                     'namespace robot_interfaces::msg { '
                     f'/** @brief {title}{details} */ struct {path.stem} {{ {field}')
        out.append(field)
    print('\n'.join(out) + '\n}; }')


if __name__ == '__main__':
    main(Path(sys.argv[1]))
