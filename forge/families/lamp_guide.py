"""The building instructions of the desk creatures that turn and nod, one action at a time, for someone who has never wired anything."""
from __future__ import annotations
from fnmatch import fnmatch
from ..assembly import Step
from ..moves import move, wire, jumpers, cable
from . import walker_guide as G
from .walker_guide import screws

OFF = "Pull the supply out of the wall before you touch a wire."


def words(m, Q):
    s = {k: v for k, v in G.words(m, None).items() if k in Q}
    return s | {f"servo_neck.{t}": "the nodding motor" for t in ("GND", "V+", "PWM")} | {"servo_pan.GND": "the turning motor", "servo_pan.V+": "the turning motor", "servo_pan.PWM": "the turning motor", "jack.+": "the screw marked + on the power socket", "jack.-": "the screw marked - on the power socket", "esp32.GPIO10": "the pin marked 10 on the brain",
                "led_ring.GND": "the copper spot marked GND on the light ring", "led_ring.5V": "the copper spot marked 5V on the light ring", "led_ring.IN": "the copper spot marked IN on the light ring"}


def steps(m, s):
    lit = s.face == "light"; dev = "light" if lit else "display"; S = []; fit = dict(tool="your fingers", fail="Pull the horn off, turn it by one tooth and press it on again. Do not turn the shaft by hand.")
    on = move("Plug the supply in, join the robot's Wi-Fi on your phone and open http://192.168.4.1. Open Trim the joints and press Centre.", parts=[], tool="phone", right="Every motor that is plugged in turns to its middle and hums softly.", test="Try to turn its shaft with two fingers. It must push back.", fail="It stays loose: pull the supply out and look at its plug. Brown belongs on the GND side.", care="Keep the shaft free. It turns at once.")
    off = move("Pull the supply out of the wall and its plug out of the power socket.", tool="your fingers", parts=[], care=OFF)
    def step(key, title, text, view, focus, moves, items=()): S.append((key, Step(len(S) + 1, title, text, view, focus, moves=moves), items))

    step("ready", "Get ready", "Clear a table and put everything from the parts list on it. Set aside an afternoon; the wiring is about 40 minutes of it.", (1, -1, .9), None, [
        move("Print the small fit gauge first (gauge.stl). Push one of your motors into its three pockets.", tool="3D printer", right="It slides by hand into the pocket with two dots and does not wobble. Then print all the parts.", fail="If the pocket with one or three dots fits better, change \"clear\" as the printed guide shows, and print the parts for that size."),
        move("Turn an M2.5 screw by hand into the metal shaft of one motor.", tool="Phillips PH1 screwdriver", right="It goes in easily for several turns. Take it out again.", fail="Do not force it. Your motors have another thread: ask the shop for MG90S with an M2.5 thread."),
        move("Take one horn with a single arm from the bag of each motor. Open the two holes of its arm that lie over the holes in the gauge, by turning a 1.5 mm drill bit in your fingers. Do this for both.", tool="1.5 mm drill bit", right="A thin M2 screw bites into the hole without splitting the arm.", fail="Use another horn from the bag if one splits."),
        move("Try the multimeter: turn it to the beeper sign and touch its two metal tips together.", tool="multimeter", right="It beeps. It beeps when electricity can flow from one tip to the other. Later it finds wires that touch and must not.", fail="Black lead in the hole marked COM, red lead in the hole marked V. Then try again.")])
    step("load", "Load the program", "Do this before the brain goes into the robot. Nothing else is connected to it yet.", (1, -1, .9), None, [
        move("Connect the brain to this computer with the USB-C cable.", tool="USB-C cable with data wires", right="A small light on the brain may come on.", fail="Try another cable: many cables only charge."),
        move("Press the button Load the program below and wait. The first time takes about ten minutes, because the computer fetches the tools for this chip.", tool="this app", flash=True, right="It says that the program is on the robot.", test="It shows the robot's Wi-Fi name and password. Write both down. Your phone lists that name.", fail="No board found: hold the button BOOT on the brain, tap RESET, let BOOT go, then press Load the program again."),
        move("Pull the USB cable out.", tool="your fingers", care="From now on the robot is fed by its wall supply. Never have both connected at the same time.")])
    step("power", "The power socket", "The lid is the bottom of the robot. All the electronics sit on it, so you wire it flat on the table.", (.9, -.8, 1.2), "jack", [
        move("Lay the lid on the table with its walls and posts up, the frame for the power socket to the left. Left is now the back of the robot.", tool="your fingers", parts=["lid"], right="It looks like the picture."),
        move("Read the label of the wall supply.", tool="your eyes", right="It says Output 5 V and 4 A (or 5 A), and its small sign shows the plus in the middle.", care="9 V or 12 V kills every part. The plug would fit all the same."),
        move("Set the power socket into its frame, round hole to the back.", tool="your fingers", parts=["jack"], right="Its two screws face the middle of the lid."),
        move("Plug the supply into the socket and then into the wall. Turn the multimeter to 20 V⎓. Red tip on the screw marked +, black tip on the screw marked -.", tool="multimeter", test="It shows 4.75 to 5.25 V, with no minus sign.", fail="A minus sign: the supply has its plus outside; do not use it. More than 5.5 V: wrong supply. 0 V: tighten both screws a little and touch the metal again."),
        off,
        move("Pull a cable tie through the two slots beside the socket and over it, and pull it tight. Cut the end off.", tool="zip tie, cutters", right="The socket does not move when you push the supply's plug in and out. Leave the plug out.")], ("lid", "jack"))
    step("driver", "Servo board and power wires", "The servo board feeds both motors and tells them where to go.", (.9, -.7, 1.3), "driver", [
        move("Lay the servo board on its four posts, green screw block to the middle of the lid.", tool="your fingers", parts=["driver"], right="Socket 0 is at the front, socket 15 at the back."),
        screws("Fix it with four M2x6 screws.", ["scr_driver_*"], care="Turn gently: the board can crack."),
        move("Cut 6 cm of the red wire and 6 cm of the black wire. Take 6 mm of rubber off all four ends and twist the copper of each tight.", tool="wire stripper", right="Bright copper, all hairs still there.", fail="If you cut hairs of copper, cut the end off and use the next larger hole of the stripper."),
        *[w for c in ("red", "black") for w in (wire(m, f"power, {c}", end=0, what=f"one end of the {c} wire"), wire(m, f"power, {c}", end=1, what=f"the other end of the {c} wire", care="Red on +, black on -. Swapped, the servo board dies the moment you plug in. Look twice." if c == "red" else None))],
        move("Turn the multimeter to the beeper and touch the two screws of the green block.", tool="multimeter", test="No beep that stays. One short beep is fine.", fail="A hair of copper bridges the two screws. Loosen, twist, tighten.", wires=[["power, red", None], ["power, black", None]])], ("driver", "scr_driver_*"))
    step("brain", "The brain and its wires", "The thin wires have a small black socket at each end and just push on. Peel them off the ribbon one by one. If your set has other colours, take any: only the two ends matter.", (1, -.9, 1.2), "esp32", [
        move("Read the names printed on the brain beside its pins and copy both rows onto two strips of tape. They will be hidden soon.", tool="tape and pen", right="From the USB socket one row is 5V, GND, 3V3, 1, 2, 3, 4, 5, 6 and the other TX, RX, 13, 12, 11, 10, 9, 8, 7.", light=["esp32"]),
        move("Lay the brain on its two rails, pins up, USB socket to the edge of the lid.", tool="your fingers", parts=["esp32"], right="It lies flat and touches the small wall behind it. Stick each strip on the lid beside its own row: turning the board over has swapped left and right."),
        screws("Lay the small bar over the last three pins of each row, so that the pins come up through its slots, and tighten its two M2x6 screws.", ["board_clamp", "scr_esp_*"], right="The brain cannot move."),
        *jumpers(m, "servo board to brain"), *jumpers(m, "data to servo board"),
        move("Check two pins once more: the wire from V+ goes to 5V, the wire from VCC goes to 3V3.", tool="your eyes", right="V+ and VCC sit side by side on the servo board. V+ is 5 V for the motors. VCC is 3.3 V for the electronics.", fail="Move the socket before you plug in.", care="Swapped, 5 V runs into the brain and kills it.", wires=[["servo board to brain", 1], ["servo board to brain", 2]])], ("esp32", "board_clamp", "scr_esp_*"))
    step("ask", "Ask the robot if its wiring is right", "The robot tests its own wires and tells you which one to look at.", (1, -.9, 1.2), "esp32", [
        move("Push the supply's plug into the socket, then plug it into the wall.", tool="your fingers", right="The brain gets faintly warm, nothing gets hot.", care="If anything gets hot or smells, pull the supply out of the wall at once."),
        move("On your phone join the robot's Wi-Fi with the name and password you wrote down, and open http://192.168.4.1.", tool="phone", right="You see the robot's page.", fail="No page: the phone may have gone back to your home Wi-Fi. Join the robot's again and allow a network without internet. No Wi-Fi of that name: look at the wires on 5V and GND of the brain."),
        move("Open Check the wiring.", tool="phone", test="Servo board says Yes.", fail="It says NO: pull the supply out, push the five sockets down again and compare them with the picture.", wires=[["servo board to brain", None], ["data to servo board", None]]), off])
    step("base", "Motor into the base", "Put the lid aside. This is the round base, upside down.", (1, -1, -.8), "servo_pan", [
        move("Lay the base upside down.", tool="your fingers", parts=["base"], right="The low opening for the power plug is at the back.", care="Do not drill the small screw holes wider: the screws cut their own thread in them."),
        move("Lower one motor in with its shaft down, through the hole in the middle.", tool="your fingers", parts=["servo_pan"], right="Its two ears lie flat and the shaft stands in the centre of the base. The wire hangs out."),
        screws("Two M2x8 screws go through its ears.", ["scr_servo_pan_*"])], ("base", "servo_pan", "scr_servo_pan_*"))
    step("pan", "Centre the turning motor", "The base stays loose from its lid until the end, so that you can reach the plugs. Lay it on its side beside the lid. The picture shows it see-through and in its place.", (1, .9, 1.0), "horn_pan", [
        wire(m, "pan lead", what="the wire of the motor in the base"), on,
        move("Look from above. Press a horn on the shaft, with its arm pointing to the front.", parts=["horn_pan"], right="Front is the side opposite the power plug.", **fit), off], ("horn_pan",))
    step("column", "The column", "", (1, -1, .9), "column", [
        move("Stand the base upright beside the lid, its wire led out below. Set the column over the horn so that the arm drops into its slot.", tool="your fingers", parts=["column"], right="It lies flat, and its round hole for wires is at the back."),
        screws("Two thin M2x6 screws go from above into the arm.", ["scr_horn_pan_0", "scr_horn_pan_1"]),
        screws("One thicker M2.5x6 screw goes down the middle hole into the metal shaft.", ["scr_horn_pan_c"], right="The column has no play.")], ("column", "scr_horn_pan_*"))
    if lit:
        power, data = cable(m, "light power"), cable(m, "light data")
        step("light", "Build the light", "This is the only place where you solder. Solder is a metal that melts and glues copper to copper. Try it first on two scraps of wire.", (-1, -.6, .5), "head", [
            move("Peel off a black, a red and a green thin wire. Cut the socket off one end of each and take 3 mm of rubber off there. Twist the copper.", tool="wire stripper", right="The other ends still have their black socket."),
            move("Heat the iron. Hold its tip on a bare wire end for two seconds and touch the wire with the solder. Do this for all three wires.", tool="soldering iron, solder", right="The copper turns silver.", care="The tip has about 350 degrees. Put it back in its stand each time, open a window, and wash your hands afterwards."),
            move("Bend one leg of the diode into a small loop, hook the red wire's bare end in and solder it. It is the leg at the end without the stripe.", tool="soldering iron, solder", right="The end with the stripe is still free.", fail="Turned round, the light stays dark. Unsolder it and turn it."),
            wire(m, "light power", 0, 1, what="the black wire"), wire(m, "light power", 1, 1, what="the free leg of the diode, the end with the stripe"), wire(m, "light data", 0, 1, what="the green wire"),
            move("Turn the multimeter to the beeper and touch 5V and GND on the ring.", tool="multimeter", test="No beep that stays.", fail="Solder bridges the two spots. Heat it and wipe it away with the tip."),
            move("Wrap tape round the diode and its bare legs.", tool="tape", right="No bare metal is left on the red wire."),
            move("Lay the shade on its front. Drop in the white disc, then the ring with its lights to the disc.", tool="your fingers", parts=["head", "diffuser", "led_ring"], right="The ring lies flat."),
            screws("Lay the bar across the ring and tighten its two M2x6 screws until the ring just stops moving.", ["face_bar", "scr_face_*"])], ("head", "diffuser", "led_ring", "face_bar", "scr_face_*"))
    else:
        step("face", "Build the face", "", (-1, -.6, .5), "head", [
            move("Lay the face half of the head on its front and drop the visor, the thin frame, into it.", tool="your fingers", parts=["head", "visor"], right="The frame lies flat round the window."),
            move("Peel the film off the display and lay it on the frame, glass down, with its four pins at the chin.", tool="your fingers", parts=["oled", "oled_glass"], right="Seen from the front the glass sits in the middle of the window."),
            screws("Lay the bar across the back of the display and tighten its two M2x6 screws until the display just stops moving.", ["face_bar", "scr_face_*"], care="The glass cracks if you force it."),
            *[wire(m, "display cable", k, 1, what=f"one end of {'an' if c['color'][0] in 'aeiou' else 'a'} {c['color']} wire", care="Read the names printed beside the pins: some displays have GND and VCC the other way round. Swapped, the display breaks." if k < 2 else None) for k, c in enumerate(cable(m, "display cable").cores)]], ("head", "visor", "oled", "oled_glass", "face_bar", "scr_face_*"))
    names = ["light power", "light data"] if lit else ["display cable"]
    step("join", "Join neck and head", "", (-1, .6, .5), "neck", [
        move(f"Lead the {dev}'s wires through the slot in the neck, and lay the neck half on the back of the head.", tool="your fingers", parts=["neck"], wires=[[n, None] for n in names], right="Both outlines match and no wire is squeezed."),
        screws("Drive four M2x8 screws from behind.", ["scr_head_*"])], ("neck", "scr_head_*"))
    step("tilt", "Nodding motor", "", (.6, -1, .6), "servo_neck", [
        move("Lead the plug of the second motor down through the round hole in the column and out at the bottom of the base.", tool="tweezers", right="The plug hangs out of the base.", fail="It sticks: turn the column until the hole stands over the curved slot below.", wires=[["tilt lead", None]]),
        move("Lay the motor between the two posts of the column, shaft pointing to the robot's left, the shaft's end of the motor nearer the front.", tool="your fingers", parts=["servo_neck"], right="Its ears lie against the posts."),
        screws("Two M2x8 screws go in from the robot's left.", ["scr_servo_neck_*"]), wire(m, "tilt lead", what="the wire of the nodding motor")], ("servo_neck", "scr_servo_neck_*"))
    step("tilthorn", "Centre the nodding motor", "", (.6, 1, .6), "horn_neck", [on, move("Press a horn on its shaft, with the arm pointing straight to the front.", parts=["horn_neck"], right="The arm lies level.", **fit), off], ("horn_neck",))
    step("head", "Put the head on", "", (.4, 1, .6), "neck", [
        move("Hold the head just left of the horn, then slide it to the right until the arm sits in its slot.", tool="your fingers", parts=[], right="The head sits in the middle over the base."),
        screws("Two thin M2x6 screws go into the arm, from the left.", ["scr_horn_neck_0", "scr_horn_neck_1"]), screws("One thicker M2.5x6 screw goes into the metal shaft.", ["scr_horn_neck_c"], right="The head has no play.")], ("scr_horn_neck_*",))
    step("wires", f"The {dev}'s wires", "", (-1, .5, 1.0), "driver", [
        move(f"Lead the {dev}'s wires, one after the other, down through the round hole in the column and out at the bottom of the base.", tool="tweezers", right="All ends hang out of the base. Leave a loose bow behind the head, so that it can nod.", fail="A socket sticks: turn it so that its flat side lies along the other wires.", wires=[[n, None] for n in names]),
        *[wire(m, n, k, 0, what=f"the {c['color']} wire of the {dev}") for n in names for k, c in enumerate(cable(m, n).cores)]])
    step("test", "Test it open", "Do this while you can still reach the plugs.", (1, -1, .8), "head", [
        move("Stand the base upright on two equal stacks of books, with the lid between them and the wires hanging free. Plug the supply in.", tool="books", test=("The light comes on." if lit else "The face opens its eyes."), fail=f"It stays dark: pull the supply out and compare the {dev}'s wires with the picture, at both ends."),
        move("Open Check the wiring on your phone and press one joint after another.", tool="phone", test="Only the joint you pressed waves, three times.", fail="The other joint waves: the two plugs are swapped. Nothing waves: pull the supply out and turn that plug round."),
        move("Open Trim the joints, press Centre, and nudge each joint until the head looks straight ahead and level. Then press Save.", tool="phone", right="It looks like the picture.", fail="A joint needs more than 15 degrees: pull the supply out, take its three horn screws out and put the horn on one tooth further."), off])
    step("close", "Close the base", "", (1, -1, -.8), "lid", [
        move("Turn the column slowly by hand to each side, about 60 degrees and no further.", tool="your hands", right="No wire pulls tight.", fail="Feed 3 cm more wire down into the base."),
        move("Fold the wires flat over the boards, away from the motor in the middle. Turn the lid until its power socket and the brain's USB socket stand in their openings, and press it on.", tool="your fingers", parts=[], light=["lid"], right="The lid lies flat all round.", fail="It stands off: a wire is between lid and base. Open it and fold again. Never pull it shut with the screws."),
        screws("Hold the lid shut, lay the robot on its side on a soft cloth and drive in four M2x8 screws from below.", ["scr_lid_*"])], ("scr_lid_*",))
    step("feet", "Rubber feet", "", (1, -1, -.8), "pad_0", [move("Peel six rubber feet off their paper and press one into each ring under the lid.", tool="your fingers", parts=["pad_*"], right="It does not slide on the table.")], ("pad_*",))
    step("first", "Switch it on", "", (1, -1, .6), None, [move("Set it on the table, push the supply's plug in at the back and plug it into the wall.", tool="your fingers", test="The two joints wake one after the other and it looks straight ahead. Then it looks around by itself.", fail="A joint buzzes or runs to one end: pull the supply out at once and look at that joint's horn.", care="Do not turn the column by hand while it is on.")])
    at = {k: x.n for k, x, _ in S}
    for i in m.items: i.step = next((x.n for _, x, names in S if any(fnmatch(i.name, p) for p in names)), None) or G._lost(i)
    for sub in m.meta["subassemblies"].values(): sub["step"] = at[sub["step"]]
    return [x for _, x, _ in S]


AFTER = [("When something is wrong", "It restarts when it moves: the supply is weaker than 4 A, or a power wire is loose under its screw.\nThe head droops: tighten the middle screw of the nodding horn, then its two arm screws.\nThe wires pull at one end of the turn: feed 3 cm more wire down into the base.\nA joint does not move: open Check the wiring on the robot's page. It tells you what does not answer."),
         ("Safety", "Pull the supply out of the wall before you open the base.\nDo not use a supply with a damaged case or cable: it carries mains voltage. Never open one. Keep it dry.")]
