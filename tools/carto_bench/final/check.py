"""Prove that final/turtlebot3_2d.lua resolves to the same values as the tested configs/T3a05_S30_W10_R025.lua, and list what differs from the repo file. Run in carto_bench."""
import ctypes as C, sys
L = C.CDLL('liblua5.4.so.0'); L.luaL_newstate.restype = C.c_void_p; L.lua_tolstring.restype = C.c_char_p
P, I, S = C.c_void_p, C.c_int, C.c_char_p
L.luaL_openlibs.argtypes = [P]; L.luaL_loadstring.argtypes = [P, S]; L.lua_pcallk.argtypes = [P, I, I, I, C.c_ssize_t, P]; L.lua_tolstring.argtypes = [P, I, P]
DIR = '/opt/ros/lyrical/share/cartographer/configuration_files/'
def values(path):
    s = L.luaL_newstate(); L.luaL_openlibs(s)
    code = f'''function include(f) dofile("{DIR}"..f) end
local o = dofile("{path}"); local r = {{}}
local function walk(t, p) for k, v in pairs(t) do if type(v) == "table" then walk(v, p..k..".") else r[#r+1] = p..k.."="..tostring(v) end end end
walk(o, ""); return table.concat(r, "\\n")'''
    bad = L.luaL_loadstring(s, code.encode()) or L.lua_pcallk(s, 0, 1, 0, 0, None); text = L.lua_tolstring(s, -1, None).decode()
    assert not bad, text
    return dict(x.split('=', 1) for x in text.split('\n'))
repo, final, tested = map(values, (sys.argv[1] if len(sys.argv) > 1 else '../src/turtlebot3_manipulation_cartographer/config/turtlebot3_2d.lua', 'final/turtlebot3_2d.lua', 'configs/T3a05_S30_W10_R025.lua'))
print(len(tested), 'values; changed from the repo file:')
for k in sorted(final): 
    if repo.get(k) != final[k]: print(f'  {k}: {repo.get(k)} -> {final[k]}')
assert final == tested, {k: (final.get(k), tested.get(k)) for k in final.keys() | tested.keys() if final.get(k) != tested.get(k)}
print('same as the tested T3a05_S30_W10_R025: yes')
