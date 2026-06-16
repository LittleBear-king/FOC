"""Scan all markdown files for backtick issues."""
import os, re, glob

root = r'c:\baidunetdiskdownload\ODrive-master\foc-industrial-series'
md_files = glob.glob(os.path.join(root, '**', '*.md'), recursive=True)

BT = chr(96)  # backtick

too_many = []   # 4+ backticks
too_few = []    # 1 or 2 backticks as standalone line
unbalanced = [] # odd number of fence markers

for path in md_files:
    with open(path, 'r', encoding='utf-8', errors='ignore') as f:
        content = f.read()
    content = content.replace('\x00', '')
    lines = content.split('\n')

    # Count fence markers
    fence_count = 0
    for line in lines:
        stripped = line.strip()
        # A fence is a line starting with 3 backticks
        if re.match(r'^' + BT*3 + r'(\w*)$', stripped):
            fence_count += 1

    for i, line in enumerate(lines, 1):
        stripped = line.strip()

        # 4+ backticks
        m = re.match(r'^(' + BT + r'{4,})(\w*)$', stripped)
        if m:
            count = len(m.group(1))
            too_many.append((path, i, count, stripped[:80]))

        # 1 or 2 backticks as standalone line (looks like broken fence)
        m2 = re.match(r'^(' + BT + r'{1,2})$', stripped)
        if m2:
            count = len(m2.group(1))
            too_few.append((path, i, count))

    if fence_count % 2 != 0:
        unbalanced.append((path, fence_count))

rel = lambda p: os.path.relpath(p, root)

print('=== TOO MANY (4+ backticks) ===')
for p, line, count, preview in too_many:
    print(f'{rel(p)}:{line}: {count}BT -> {preview}')
print(f'  Total: {len(too_many)}')

print()
print('=== TOO FEW (1-2 backticks as standalone line) ===')
for p, line, count in too_few:
    print(f'{rel(p)}:{line}: {count} backtick(s)')
print(f'  Total: {len(too_few)}')

print()
print('=== UNBALANCED FENCES ===')
for p, count in unbalanced:
    print(f'{rel(p)}: {count} markers (odd)')
print(f'  Total: {len(unbalanced)}')
