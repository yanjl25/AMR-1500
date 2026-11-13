"""Compatibility dispatch only. Never changes cwd, arguments or tool policy."""
from pathlib import Path


def execute(namespace, relative):
    root=Path(__file__).resolve().parent
    target=(root/relative).resolve()
    if not target.is_relative_to(root) or not target.is_file():
        raise RuntimeError('Missing tool implementation; copy the complete tools tree or use tool_catalog.py export: '+relative)
    # Execute in the existing module dictionary: imports, importlib loading and
    # monkeypatching keep their original semantics. __file__/code filename point
    # to the real source so evidence hashes never identify just a wrapper.
    namespace['__file__']=str(target)
    exec(compile(target.read_bytes(),str(target),'exec'),namespace)
