import os, re, sys

root_dir = sys.argv[1] if len(sys.argv) > 1 else '.'
issues = []

for root, dirs, files in os.walk(root_dir):
    for f in files:
        if not f.endswith('.md'):
            continue
        path = os.path.join(root, f).replace('\\', '/')
        with open(path, 'r', encoding='utf-8', errors='ignore') as fh:
            content = fh.read()
        content = content.replace('\x00', '')
        lines = content.split('\n')

        # 1. Non-standard backtick count (not exactly 3)
        for i, line in enumerate(lines, 1):
            stripped = line.strip()
            m = re.match(r'^(BT+)(.*)', stripped.replace('`', 'BT'))
            if m:
                real_count = len(m.group(1))  # each 'BT' = 1 backtick
                if real_count != 3:
                    preview = stripped[:70]
                    issues.append((path, i, f'{real_count} backticks: {preview}'))

        # 2. Check for unbalanced pairs
        markers = 0
        for line in lines:
            stripped = line.strip()
            if re.match(r'^```', stripped):
                markers += 1
        if markers % 2 != 0:
            issues.append((path, 0, f'UNBALANCED: {markers} backtick markers (odd number)'))

for path, line, msg in issues:
    print(f'{path}:{line}: {msg}')

print(f'\nTotal issues: {len(issues)}')
