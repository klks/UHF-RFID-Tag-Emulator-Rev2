"""Minimal KiCad s-expression parser / writer."""
BS = chr(92)

class Q(str):
    """quoted string"""
    pass

def parse(s):
    i = 0
    stack = [[]]
    n = len(s)
    while i < n:
        c = s[i]
        if c == '(':
            stack.append([]); i += 1
        elif c == ')':
            l = stack.pop(); stack[-1].append(l); i += 1
        elif c == '"':
            j = i + 1; b = []
            while s[j] != '"':
                if s[j] == BS:
                    j += 1
                    ch = s[j]
                    b.append({'n': '\n', 't': '\t'}.get(ch, ch))
                else:
                    b.append(s[j])
                j += 1
            stack[-1].append(Q(''.join(b))); i = j + 1
        elif c.isspace():
            i += 1
        else:
            j = i
            while not s[j].isspace() and s[j] not in '()':
                j += 1
            stack[-1].append(s[i:j]); i = j
    return stack[0][0]

def esc(x):
    return '"' + x.replace(BS, BS + BS).replace('"', BS + '"').replace('\n', BS + 'n') + '"'

def dump(x, ind=0):
    if isinstance(x, Q):
        return esc(x)
    if isinstance(x, str):
        return x
    if isinstance(x, (int,)):
        return str(x)
    if isinstance(x, float):
        s = ('%.6f' % x).rstrip('0').rstrip('.')
        return s if s not in ('-0', '') else '0'
    # list
    simple = all(not isinstance(e, list) for e in x)
    if simple:
        return '(' + ' '.join(dump(e) for e in x) + ')'
    out = '(' + dump(x[0])
    k = 1
    while k < len(x) and not isinstance(x[k], list):
        out += ' ' + dump(x[k]); k += 1
    pad = '\t' * (ind + 1)
    for e in x[k:]:
        out += '\n' + pad + dump(e, ind + 1)
    out += '\n' + '\t' * ind + ')'
    return out

def f(l, k):
    return [x for x in l if isinstance(x, list) and x and x[0] == k]

def f1(l, k):
    r = f(l, k)
    return r[0] if r else None

def prop(l, name):
    for p in f(l, 'property'):
        if p[1] == name:
            return p
    return None
