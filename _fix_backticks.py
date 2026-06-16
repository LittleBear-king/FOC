"""Fix non-standard backtick code fences in markdown files.

Issues found across the docs:
1. Code blocks using 2 backticks (``) instead of 3 (```)  -- most common
2. Code blocks using 4-10 backticks instead of 3
3. Unbalanced code block markers
"""

import os
import re
import sys
import glob

def fix_opening_fences(text):
    """Normalize all backtick code fences to exactly 3."""
    lines = text.split('\n')
    new_lines = []
    for line in lines:
        stripped = line.strip()
        # Match lines that are ONLY backticks with optional language tag
        m = re.match(r'^(`+)(\w*)$', stripped)
        if m:
            count = len(m.group(1))
            if count != 3:
                # Preserve the indentation
                indent = line[:len(line) - len(line.lstrip())]
                lang = m.group(2)
                if lang:
                    new_lines.append(indent + '```' + lang)
                else:
                    new_lines.append(indent + '```')
            else:
                new_lines.append(line)
        else:
            new_lines.append(line)
    return '\n'.join(new_lines)

def count_fence_markers(text):
    """Count opening/closing fence markers."""
    lines = text.split('\n')
    count = 0
    for line in lines:
        stripped = line.strip()
        if re.match(r'^```\w*$', stripped):
            count += 1
    return count

def main():
    root = sys.argv[1] if len(sys.argv) > 1 else '.'
    fixed_count = 0
    unbalanced_files = []

    md_files = glob.glob(os.path.join(root, '**', '*.md'), recursive=True)

    for path in md_files:
        with open(path, 'r', encoding='utf-8', errors='ignore') as f:
            original = f.read()

        # Remove null bytes
        original = original.replace('\x00', '')

        # Fix non-standard fences
        fixed = fix_opening_fences(original)

        # Check if we changed anything
        if fixed != original:
            with open(path, 'w', encoding='utf-8') as f:
                f.write(fixed)
            old_count = count_fence_markers(original)
            new_count = count_fence_markers(fixed)
            print(f'FIXED: {path} (markers: {old_count} -> {new_count})')
            fixed_count += 1

        # Check for unbalanced
        markers = count_fence_markers(fixed)
        if markers % 2 != 0:
            unbalanced_files.append((path, markers))

    print(f'\n---')
    print(f'Files fixed: {fixed_count}')
    if unbalanced_files:
        print(f'\nUNBALANCED FILES (need manual fix):')
        for path, count in unbalanced_files:
            print(f'  {path}: {count} markers (odd)')

if __name__ == '__main__':
    main()
