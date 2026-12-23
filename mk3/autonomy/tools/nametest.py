"""Names given twice in a class: a constant or method defined again further down, or one attribute set for two things in __init__. The later one wins without a word.
nametest.py      exit code 1 if there is one"""
import ast, glob, os, sys

D, bad = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."), []
for f in sorted(glob.glob(D + "/*.py")):
    for c in [n for n in ast.walk(ast.parse(open(f).read())) if isinstance(n, ast.ClassDef)]:
        fixed, own = {}, {}

        def names(t):
            return sum((names(e) for e in t.elts), []) if isinstance(t, ast.Tuple) else [t]
        for n in c.body:
            if isinstance(n, ast.FunctionDef) and not n.decorator_list:
                fixed.setdefault(n.name, []).append(n.lineno)
            elif isinstance(n, ast.Assign):
                for q in sum((names(t) for t in n.targets), []):
                    if isinstance(q, ast.Name):
                        fixed.setdefault(q.id, []).append(n.lineno)
            if isinstance(n, ast.FunctionDef) and n.name == "__init__":
                for m in n.body:                                    # only what stands in it one after the other: branches may set the same
                    if isinstance(m, ast.Assign):
                        for q in sum((names(t) for t in m.targets), []):
                            if isinstance(q, ast.Attribute) and isinstance(q.value, ast.Name) and q.value.id == "self":
                                own.setdefault(q.attr, []).append(m.lineno)
        bad += [f"{os.path.basename(f)} {c.name}.{k}: lines {v}" for k, v in fixed.items() if len(v) > 1]
        bad += [f"{os.path.basename(f)} {c.name}: self.{k} set in __init__ in lines {v}" for k, v in own.items() if len(v) > 1]
        bad += [f"{os.path.basename(f)} {c.name}: self.{k} (line {v[0]}) hides the class's own {k} (line {fixed[k][0]})" for k, v in own.items() if k in fixed]
print("\n".join(bad) or "nametest: PASS")
sys.exit(bool(bad))
