#!/usr/bin/env python3
"""
Builds gender-reveal.xml, a Blockly program for the Visual Programming tab
(More actions > Load Program).

The program counts the cubes the camera sees, teases a few of them, then
picks up a cube of the chosen colour and waves it. The colour is the
"reveal_colour" text at the bottom of the settings blocks (kept low so it is
off screen when the program opens) - set it to pink or blue just before the
reveal.

Run this script again after changing it; the XML is what gets loaded.
"""
import os
from xml.sax.saxutils import escape

VARS = {}


def var_id(name):
    return VARS.setdefault(name, "v_" + name)


# ---- value blocks -------------------------------------------------------
def num(n):
    return f'<block type="math_number"><field name="NUM">{n}</field></block>'


def text(s):
    return f'<block type="text"><field name="TEXT">{escape(s)}</field></block>'


def get(name):
    return f'<block type="variables_get"><field name="VAR" id="{var_id(name)}">{name}</field></block>'


def arith(op, a, b):
    return (f'<block type="math_arithmetic"><field name="OP">{op}</field>'
            f'<value name="A">{a}</value><value name="B">{b}</value></block>')


def compare(op, a, b):
    return (f'<block type="logic_compare"><field name="OP">{op}</field>'
            f'<value name="A">{a}</value><value name="B">{b}</value></block>')


def logic_and(a, b):
    return (f'<block type="logic_operation"><field name="OP">AND</field>'
            f'<value name="A">{a}</value><value name="B">{b}</value></block>')


def list_get(lst, index):
    return ('<block type="lists_getIndex"><mutation statement="false" at="true"></mutation>'
            '<field name="MODE">GET</field><field name="WHERE">FROM_START</field>'
            f'<value name="VALUE">{get(lst)}</value><value name="AT">{index}</value></block>')


def boolean(v):
    return f'<block type="logic_boolean"><field name="BOOL">{"TRUE" if v else "FALSE"}</field></block>'


def negate(v):
    return f'<block type="logic_negate"><value name="BOOL">{v}</value></block>'


def modulo(a, b):
    return f'<block type="math_modulo"><value name="DIVIDEND">{a}</value><value name="DIVISOR">{b}</value></block>'


def list_repeat(item, times):
    return f'<block type="lists_repeat"><value name="ITEM">{item}</value><value name="NUM">{times}</value></block>'


def list_length(lst):
    return f'<block type="lists_length"><value name="VALUE">{get(lst)}</value></block>'


def vision(kind, index):
    return f'<block type="{kind}"><value name="INDEX">{index}</value></block>'


# ---- statement blocks (each returns (open_xml, close_xml) so they chain) -
def comment(s, w=260, h=70):
    return f'<comment pinned="false" h="{h}" w="{w}">{escape(s)}</comment>'


def set_var(name, value, note=None):
    c = comment(note) if note else ""
    return (f'<block type="variables_set">{c}<field name="VAR" id="{var_id(name)}">{name}</field>'
            f'<value name="VALUE">{value}</value>', '</block>')


def change_var(name, delta):
    return (f'<block type="math_change"><field name="VAR" id="{var_id(name)}">{name}</field>'
            f'<value name="DELTA">{delta}</value>', '</block>')


def move_xyz(x, y, z, speed, note=None):
    c = comment(note) if note else ""
    return (f'<block type="move_xyz">{c}<field name="SPEED">{speed}</field>'
            f'<value name="X">{x}</value><value name="Y">{y}</value><value name="Z">{z}</value>', '</block>')


def wait(seconds):
    return (f'<block type="wait_seconds"><field name="SECONDS">{seconds}</field>', '</block>')


def simple(kind, note=None):
    c = comment(note) if note else ""
    return (f'<block type="{kind}">{c}', '</block>')


def tool_down(speed=60):
    return ('<block type="set_tool_orientation">'
            + comment("Point the gripper straight down before any moves.")
            + '<field name="ORI_X">0</field><field name="ORI_Y">0</field><field name="ORI_Z">-1</field>'
            f'<field name="ORI_ROTATION">0</field><field name="SPEED">{speed}</field>', '</block>')


def list_append(lst, value):
    return ('<block type="lists_setIndex"><mutation at="false"></mutation>'
            '<field name="MODE">INSERT</field><field name="WHERE">LAST</field>'
            f'<value name="LIST">{get(lst)}</value><value name="TO">{value}</value>', '</block>')


def list_set(lst, index, value):
    return ('<block type="lists_setIndex"><mutation at="true"></mutation>'
            '<field name="MODE">SET</field><field name="WHERE">FROM_START</field>'
            f'<value name="LIST">{get(lst)}</value><value name="AT">{index}</value>'
            f'<value name="TO">{value}</value>', '</block>')


def seq(*blocks):
    """Chain statement blocks with <next>."""
    blocks = [b for b in blocks if b]
    if not blocks:
        return ""
    open_, close = blocks[0]
    rest = seq(*blocks[1:])
    return open_ + (f"<next>{rest}</next>" if rest else "") + close


def for_range(var, frm, to, body, note=None):
    c = comment(note) if note else ""
    return (f'<block type="controls_for">{c}<field name="VAR" id="{var_id(var)}">{var}</field>'
            f'<value name="FROM">{frm}</value><value name="TO">{to}</value><value name="BY">{num(1)}</value>'
            f'<statement name="DO">{body}</statement>', '</block>')


def repeat(times, body):
    return (f'<block type="controls_repeat_ext"><value name="TIMES">{times}</value>'
            f'<statement name="DO">{body}</statement>', '</block>')


def if_(cond, then, else_=None, note=None):
    c = comment(note) if note else ""
    mut = '<mutation else="1"></mutation>' if else_ is not None else ""
    xml = (f'<block type="controls_if">{mut}{c}<value name="IF0">{cond}</value>'
           f'<statement name="DO0">{then}</statement>')
    if else_ is not None:
        xml += f'<statement name="ELSE">{else_}</statement>'
    return (xml, '</block>')


# ---- the program --------------------------------------------------------
# Move speeds in mm/s (the move block takes up to 300). They are fields on
# each move block rather than variables, so change them here and regenerate.
TRAVEL = 130    # across the mat at hover height
DESCEND = 50    # down onto a cube
LIFT = 90       # back up off a cube
SHOW = 150      # to and from the show position
WAVE = 220      # the wave itself

cx = lambda idx: list_get("cube_x", idx)
cy = lambda idx: list_get("cube_y", idx)
ccol = lambda idx: list_get("cube_colour", idx)

settings = [
    set_var("tease_count", num(3), "How many other cubes to visit first (2 or 3)."),
    set_var("hover_z", num(80), "Height (mm) to travel at above the cubes."),
    set_var("pick_z", num(-8),
            "Gripper height (mm) to grab a cube at - used for the fake pickups too. "
            "-8 puts the fingers about touching the mat (the arm's Z reads a little high). "
            "Raise it if the fingers drag on the mat."),
    set_var("show_x", num(0), "Where to show the cube off (arm frame, mm)."),
    set_var("show_y", num(180)),
    set_var("show_z", num(180)),
    set_var("wave_dx", num(60), "How far (mm) to wave left and right."),
    set_var("wave_times", num(4), "How many waves."),
    # Plain initialisers that don't depend on anything, kept up here so the
    # reveal colour sits right at the bottom of the list, out of view when the
    # program is opened.
    set_var("cube_x", '<block type="lists_create_empty"></block>'),
    set_var("cube_y", '<block type="lists_create_empty"></block>'),
    set_var("cube_colour", '<block type="lists_create_empty"></block>'),
    set_var("target", num(0), "Which cube gets revealed (lists count from 1; 0 = none found)."),
    set_var("teased", num(0)),
    set_var("reveal_colour", text("pink"),
            "SET THIS JUST BEFORE THE REVEAL: type pink or blue. "
            "It's kept at the bottom of the settings so it is off screen when the program opens."),
]

tidy = ('<block type="text_trim"><field name="MODE">BOTH</field><value name="TEXT">'
        '<block type="text_changeCase"><field name="CASE">LOWERCASE</field>'
        f'<value name="TEXT">{get("reveal_colour")}</value></block></value></block>')

start = [
    set_var("reveal_colour", tidy, "Tidy the colour up (\"Pink \" works as well as \"pink\")."),
    tool_down(),
    simple("gripper_open"),
    move_xyz(get("show_x"), get("show_y"), get("show_z"), SHOW, "Start in the show position, clear of the mat so the camera sees every cube."),
    wait(1.5),
]

snapshot = [
    set_var("cube_count", '<block type="block_count"></block>',
            "Count the cubes and remember where each one is NOW - once the arm is over the mat it can hide cubes "
            "from the camera."),
    for_range("i", num(0), arith("MINUS", get("cube_count"), num(1)), seq(
        list_append("cube_x", vision("block_x_at", get("i"))),
        list_append("cube_y", vision("block_y_at", get("i"))),
        list_append("cube_colour", vision("block_color_at", get("i"))),
    )),
]

choose = [
    for_range("k", num(1), get("cube_count"), seq(
        if_(logic_and(compare("EQ", get("target"), num(0)),
                      compare("EQ", ccol(get("k")), get("reveal_colour"))),
            seq(set_var("target", get("k")))),
    )),
]

# Tease: visit tease_count other cubes, alternating colours - other colour
# first, then a spare cube of the reveal colour, and so on - so the visits
# don't give the answer away. Falls back to any unvisited cube when a colour
# runs out.
def first_unvisited(colour_cond):
    cond = logic_and(compare("EQ", get("pick"), num(0)),
                     logic_and(negate(list_get("visited", get("k"))),
                               compare("NEQ", get("k"), get("target"))))
    if colour_cond is not None:
        cond = logic_and(cond, colour_cond)
    return for_range("k", num(1), get("cube_count"), seq(if_(cond, seq(set_var("pick", get("k"))))))


tease = [
    set_var("other_colour", text("blue"), "The colour that ISN'T being revealed."),
    if_(compare("EQ", get("reveal_colour"), text("blue")), seq(set_var("other_colour", text("pink")))),
    set_var("visited", list_repeat(boolean(False), get("cube_count"))),
    repeat(get("tease_count"), seq(
        set_var("want", get("other_colour"),
                "Alternate: other colour on visits 1 and 3, a spare cube of the reveal colour on visit 2."),
        if_(compare("EQ", modulo(get("teased"), num(2)), num(1)), seq(set_var("want", get("reveal_colour")))),
        set_var("pick", num(0)),
        first_unvisited(compare("EQ", ccol(get("k")), get("want"))),
        if_(compare("EQ", get("pick"), num(0)), seq(first_unvisited(None))),
        if_(compare("GT", get("pick"), num(0)), seq(
            move_xyz(cx(get("pick")), cy(get("pick")), get("hover_z"), TRAVEL,
                     "Fake pickup: right down, close the gripper as if grabbing, then change our mind."),
            move_xyz(cx(get("pick")), cy(get("pick")), get("pick_z"), DESCEND),
            simple("gripper_close"),
            wait(0.8),
            simple("gripper_open"),
            wait(0.4),
            move_xyz(cx(get("pick")), cy(get("pick")), get("hover_z"), LIFT),
            list_set("visited", get("pick"), boolean(True)),
            change_var("teased", num(1)),
        )),
    )),
]

tx, ty = cx(get("target")), cy(get("target"))
reveal = [
    move_xyz(tx, ty, get("hover_z"), TRAVEL, "The reveal: over the chosen cube..."),
    wait(1.5),
    move_xyz(tx, ty, get("pick_z"), DESCEND),
    simple("gripper_close"),
    wait(0.8),
    move_xyz(tx, ty, arith("ADD", get("hover_z"), num(40)), LIFT),
    move_xyz(get("show_x"), get("show_y"), get("show_z"), SHOW),
    repeat(get("wave_times"), seq(
        move_xyz(arith("MINUS", get("show_x"), get("wave_dx")), get("show_y"), get("show_z"), WAVE),
        move_xyz(arith("ADD", get("show_x"), get("wave_dx")), get("show_y"), get("show_z"), WAVE),
    )),
    move_xyz(get("show_x"), get("show_y"), get("show_z"), SHOW),
    wait(4),
    move_xyz(tx, ty, get("hover_z"), SHOW, "Put the cube back where it was and let go."),
    move_xyz(tx, ty, get("pick_z"), DESCEND),
    simple("gripper_open"),
    wait(0.5),
    move_xyz(tx, ty, get("hover_z"), LIFT),
]

finish = [
    move_xyz(get("show_x"), get("show_y"), get("show_z"), SHOW, "Finish back in the show position."),
]

main = seq(
    *settings, *start, *snapshot, *choose,
    if_(compare("GT", get("target"), num(0)),
        seq(*tease, *reveal),
        note="Only if a cube of the reveal colour was found - otherwise the arm just stays put. "
             "Check the colour is spelt pink or blue."),
    *finish,
)

variables = "".join(f'<variable id="{vid}">{name}</variable>' for name, vid in VARS.items())
xml = (f'<xml xmlns="https://developers.google.com/blockly/xml"><variables>{variables}</variables>'
       f'{main.replace("<block ", "<block x=\"20\" y=\"20\" ", 1)}</xml>')

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gender-reveal.xml")
with open(out, "w", encoding="utf-8") as f:
    f.write(xml)
print("wrote", out, len(xml), "bytes,", len(VARS), "variables")
