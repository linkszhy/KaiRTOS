"""检查源码目录说明、文档相对链接以及代码围栏。"""
import re
from pathlib import Path

root = Path(__file__).resolve().parents[1]


def tracked(path):
    return all(not part.startswith(".") and part not in {"build", "results", "__pycache__"}
               for part in path.relative_to(root).parts)


folders = [root] + [p for p in root.rglob("*") if p.is_dir() and tracked(p)]
for folder in folders:
    intro = folder / "README.md"
    assert intro.is_file() and intro.stat().st_size > 100, intro
for md in root.rglob("*.md"):
    if not tracked(md):
        continue
    body = md.read_text(encoding="utf-8")
    assert body.count("```") % 2 == 0, md
    for url in re.findall(r'\]\(([^)]+)\)', body):
        if "://" not in url:
            target = (md.parent / url.split("#")[0]).resolve()
            assert target.exists() and (target == root or root in target.parents), (md, url)
            # 文档必须能在没有 build/、results/ 或虚拟环境的干净克隆中检查。
            # 禁止把运行时生成且被 .gitignore 忽略的文件写成 Markdown 链接。
            assert tracked(target), f"documentation links to generated/ignored path: {md}: {url}"
print(f"PASS docs / {len(folders)} directory guides and local links")
