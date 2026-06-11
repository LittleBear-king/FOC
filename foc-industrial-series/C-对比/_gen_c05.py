import sys
doc = sys.argv[1]
with open(doc, 'a', encoding='utf-8') as f:
    f.write(### 2.1 TEST
)
print('done')
