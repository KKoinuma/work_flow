"""バイナリ FBX (7.x) の簡易リーダー。外部ライブラリなし (numpy 任意)。"""
import struct
import sys
import zlib


class Node:
    def __init__(self, name, props, children):
        self.name, self.props, self.children = name, props, children

    def find(self, name):
        return next((c for c in self.children if c.name == name), None)

    def findall(self, name):
        return [c for c in self.children if c.name == name]


def _read_prop(b, o):
    t = chr(b[o]); o += 1
    scal = {"Y": "<h", "C": "<?", "I": "<i", "F": "<f", "D": "<d", "L": "<q"}
    if t in scal:
        f = scal[t]; n = struct.calcsize(f)
        return struct.unpack_from(f, b, o)[0], o + n
    if t in "fdlib":
        ln, enc, clen = struct.unpack_from("<III", b, o); o += 12
        raw = b[o:o + clen]; o += clen
        if enc == 1:
            raw = zlib.decompress(raw)
        f = {"f": "f", "d": "d", "l": "q", "i": "i", "b": "?"}[t]
        return list(struct.unpack("<%d%s" % (ln, f), raw)), o
    if t in "SR":
        ln = struct.unpack_from("<I", b, o)[0]; o += 4
        v = b[o:o + ln]; o += ln
        return (v.decode("utf-8", "replace") if t == "S" else v), o
    raise ValueError("unknown prop type %r at %d" % (t, o))


def _read_node(b, o, wide):
    if wide:
        end, nprops, plen = struct.unpack_from("<QQQ", b, o); o += 24
    else:
        end, nprops, plen = struct.unpack_from("<III", b, o); o += 12
    nlen = b[o]; o += 1
    if end == 0:
        return None, o
    name = b[o:o + nlen].decode("ascii", "replace"); o += nlen
    props = []
    for _ in range(nprops):
        p, o = _read_prop(b, o); props.append(p)
    children = []
    sentinel = 25 if wide else 13
    while o < end:
        if end - o == sentinel:
            o = end; break
        c, o = _read_node(b, o, wide)
        if c is None:
            break
        children.append(c)
    return Node(name, props, children), end


def load(path):
    b = open(path, "rb").read()
    assert b[:20] == b"Kaydara FBX Binary  ", "not a binary FBX"
    ver = struct.unpack_from("<I", b, 23)[0]
    wide = ver >= 7500
    o, nodes = 27, []
    while o < len(b):
        n, o = _read_node(b, o, wide)
        if n is None:
            break
        nodes.append(n)
    return ver, Node("root", [], nodes)


def dump(node, depth=0, maxd=3):
    for c in node.children:
        ps = []
        for p in c.props[:4]:
            ps.append("[%d]" % len(p) if isinstance(p, list) else repr(p)[:40])
        print("  " * depth + c.name, " ".join(ps))
        if depth + 1 < maxd:
            dump(c, depth + 1, maxd)


if __name__ == "__main__":
    ver, root = load(sys.argv[1])
    print("version", ver)
    dump(root, 0, int(sys.argv[2]) if len(sys.argv) > 2 else 3)
