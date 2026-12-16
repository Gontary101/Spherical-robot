"""Import mimic-video modules on a CPU-only box: any top-level package that is not installed is replaced by a
permissive stub module (attribute access returns further stubs), so only the code under test has to run."""
import importlib.abc, importlib.machinery, sys, types

class _Stub(types.ModuleType):
    def __getattr__(self, name):
        if name.startswith("__") and name.endswith("__"):
            raise AttributeError(name)
        full = f"{self.__name__}.{name}"
        if full not in sys.modules:
            sys.modules[full] = _make(full)
        return sys.modules[full]
    def __call__(self, *a, **k):
        if len(a) == 1 and callable(a[0]) and not k:
            return a[0]  # used as a decorator
        return _make(self.__name__ + "()")
    def __mro_entries__(self, bases):
        return (object,)
    def __iter__(self):
        return iter(())

def _make(name):
    m = _Stub(name); m.__path__ = []; m.__file__ = f"<stub {name}>"
    return m

class _Finder(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    def __init__(self, stub_roots): self.stub_roots = set(stub_roots)
    def find_spec(self, fullname, path, target=None):
        root = fullname.split(".")[0]
        if root in self.stub_roots or (root in _MISSING and "." not in fullname) or root in _STUBBED:
            _STUBBED.add(root)
            return importlib.machinery.ModuleSpec(fullname, self, is_package=True)
        return None
    def create_module(self, spec): return _make(spec.name)
    def exec_module(self, module): pass

_MISSING, _STUBBED = set(), set()

class _Fallback(importlib.abc.MetaPathFinder):
    """Last on sys.meta_path: a top-level module nobody else could find gets stubbed."""
    def __init__(self, finder, code_roots): self.finder, self.code_roots = finder, tuple(code_roots)
    def _importer(self):
        f = sys._getframe(2)
        while f is not None and (f.f_code.co_filename.startswith("<frozen") or "importlib" in f.f_code.co_filename):
            f = f.f_back
        return "" if f is None else f.f_code.co_filename
    def find_spec(self, fullname, path, target=None):
        if "." not in fullname and self._importer().startswith(self.code_roots):
            _MISSING.add(fullname)
            return self.finder.find_spec(fullname, path, target)
        return None

def install(stub_roots=(), code_roots=()):
    """stub_roots: always stubbed. code_roots: directories whose missing imports get stubbed."""
    f = _Finder(stub_roots)
    sys.meta_path.insert(0, f)
    sys.meta_path.append(_Fallback(f, code_roots))
