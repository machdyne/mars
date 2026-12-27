from mars.sexpr import Sym, dumps, find, get, loads


def test_roundtrip_keeps_symbols_strings_and_numbers():
    src = '(kicad_pcb (version 20221018) (net 1 "/D 0") (segment (start 1.5 -2) (end 3 4e-3) (layer "F.Cu")))'
    t = loads(src)
    assert t[0] == Sym("kicad_pcb")
    assert get(t, "net")[2] == "/D 0"
    seg = find(t, "segment")[0]
    assert get(seg, "start")[1:] == [1.5, -2]
    assert loads(dumps(t)) == t


def test_escaped_quotes():
    t = loads(r'(a "say \"hi\"")')
    assert t[1] == 'say "hi"'
    assert loads(dumps(t)) == t
