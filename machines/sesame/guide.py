"""Sesame's building instructions, one action at a time. It is the one machine here that must be soldered: Dorian Todd's design wires its board by hand."""
from fnmatch import fnmatch
from forge.assembly import Step
from forge.moves import move, wire, cable
from forge.families.walker_guide import screws, _lost

WHO = dict(R1="right front hip", R2="right rear hip", L1="left front hip", L2="left rear hip", R4="right rear foot", R3="right front foot", L3="left front foot", L4="left rear foot")
OFF = "Switch off and pull the battery's plug apart."


def words(PINS):
    s = {f"servo_{n}.{t}": f"the motor {n}" for n in WHO for t in ("GND", "V+", "PWM")}
    for k, n in enumerate(PINS): s |= {f"servo_plugs.{t} {k}": f"the three pins at the tape {n} on the socket board" for t in ("GND", "5V", "S")} | {f"servo_plugs.hole {k}": f"the hole behind the S pin at the tape {n} on the socket board"}
    s |= {f"servo_plugs.{t} 8": "the three pins at the tape 5V IN on the socket board" for t in ("GND", "5V", "S")}
    s |= {"servo_plugs.5V rail": "the free end of the middle bare wire (5 V) on the socket board", "servo_plugs.GND rail": "the free end of the front bare wire (GND) on the socket board", "s2_mini.VBUS": "the hole marked VBUS on the brain", "s2_mini.GND": "the hole marked GND in the outer row of the brain, next to VBUS",
          "s2_mini.GND inner": "the hole marked GND in the inner row of the brain", "s2_mini.3V3": "the hole marked 3V3 on the brain"} | {f"s2_mini.{n}": f"the hole marked {n} on the brain" for n in (*PINS.values(), 33, 35)} | {f"oled.{p}": f"the pin marked {p} on the display" for p in ("GND", "VCC", "SCL", "SDA")}
    return s | {"battery.+": "the battery", "battery.-": "the battery", "plug.+": "the red wire of the new plug", "plug.-": "the black wire of the new plug", "fuse.1": "one wire of the fuse holder", "fuse.2": "the other wire of the fuse holder", "switch.1": "one wire of the switch", "switch.2": "the other wire of the switch",
                "buck.IN+": "the red input wire of the converter", "buck.IN-": "the black input wire of the converter", "buck.OUT+": "the converter", "buck.OUT-": "the converter"}


def steps(m, ORDER, PINS):
    S = []; iron = "soldering iron, solder"
    def step(key, title, text, view, focus, moves, items=()): S.append((key, Step(len(S) + 1, title, text, view, focus, moves=moves), items))
    def beep(do, right, fail, **k): return move("Multimeter on the beeper sign. " + do, tool="multimeter", test=right, fail=fail, **k)
    def splice(name, end, other):
        c = cable(m, name).cores[0]; w = wire(m, name, 0, end)
        return w | dict(do=f"Slide 2 cm of shrink tube, the narrowest that goes over both wires, over {other}. Take 8 mm of rubber off if the end is not bare. Lay the bare end over the bare end of {m.meta['say'][c['b' if end else 'a']]}, so that the two wires leave in opposite directions, twist them and solder them.", right="Shiny solder has soaked into both wires.", test="Pull gently. They must stay together.", fail="Heat the copper for two seconds longer, then touch the copper, not the iron, with the solder.", care="Tube first: once the wires are joined it no longer goes on.")
    shrink = lambda what: move(f"Push the tube over {what} and warm it with a lighter or hair dryer, from a hand's width away.", tool="lighter or hair dryer", right="The tube has shrunk tight and no metal shows.", fail="Metal shows: wrap tape round it.", care="Keep the flame away from the battery, the motors and the print.")
    hips = [("R1", "R3"), ("R2", "R4"), ("L1", "L3"), ("L2", "L4")]

    step("ready", "Get ready", "This robot is soldered by hand. If it is your first build, take a day and do the practice in this step first. Spot, Tuck, Pip, Mochi and Grumbles have the same kind of motors and need no soldering.", (1, -1, .9), None, [
        move("Turn an M2.5 screw by hand into the metal shaft of one motor.", tool="Phillips PH1 screwdriver", right="It goes in easily for several turns. Take it out again.", fail="Do not force it. Ask the shop for MG90S motors with an M2.5 thread."),
        move("Turn the multimeter to the beeper sign and touch its two metal tips together.", tool="multimeter", right="It beeps. It beeps when electricity can flow from one tip to the other.", fail="Black lead in the hole marked COM, red lead in the hole marked V. Then try again."),
        move("Wet the sponge, plug the soldering iron in, set it to 350 degrees and wait three minutes.", tool="soldering iron", right="Solder melts at once when it touches the tip.", care="The tip burns skin and tables. Put it back in its stand each time, wear glasses, open a window, and wash your hands afterwards."),
        move("Practise: push three pins through a scrap of the perforated board. Hold the tip against pin and copper ring together for two seconds, touch the ring with the solder, take the solder away, then the iron.", tool=iron, right="Each joint is a small shiny hill that touches the pin and the whole ring.", fail="A ball that sits on top is a bad joint: heat pin and ring longer. Do ten of them before you go on.")])
    step("hips", "Horns into the four hip joints", "The hip joints are R1, R2, L1 and L2 in the printing list. R is the robot's right, L its left, 1 is front, 2 is rear.", (1, -1, -.5), "femur_R1", [
        move("Take eight one-sided horns from the bags of the motors. Press one into each of the two seats of every hip joint, the short side first.", tool="your fingers", parts=["femur_*", "horn_*"], right="Each horn lies level in its seat, toothed hole outwards.", fail="It stands up: turn it round. Do not cut it."),
        screws("Open the second hole of each horn arm, counted from the toothed hole, with a 1.5 mm drill bit turned in your fingers. Then drive one M2x5 screw through each. That is eight screws.", ["scr_*_arm"])], ("femur_*", "horn_*", "scr_*_arm"))
    step("feet", "Motors into the four feet", "", (1, -1, .5), "servo_R3", [
        *[move(f"Slide a motor into the foot {f}, shaft at the top, and lead its wire out through the slot. Write {f} on tape and stick it on its plug.", tool="your fingers, tape and pen", parts=[f"foot_{f}", f"servo_{f}"], right="The two ears of the motor lie against the foot.") for _, f in hips],
        screws("Fix each motor with two M2x5 screws. That is eight screws.", [f"scr_{f}_ear*" for _, f in hips], care="Stop when the head touches: the screw holds in only 2 mm of plastic.")], tuple(x for _, f in hips for x in (f"foot_{f}", f"servo_{f}", f"scr_{f}_ear*")))
    step("load", "Load the program", "Do this while nothing is soldered to the brain yet.", (1, -1, .9), None, [
        move("Connect the brain, the small board named S2 Mini, to this computer with the USB-C cable.", tool="USB-C cable with data wires", right="Nothing gets warm.", fail="Try another cable: many cables only charge."),
        move("Hold the button marked 0 on the brain, tap the button RST, and let 0 go. Then press the button Load the program below and wait. The first time takes about ten minutes.", tool="this app", flash=True, right="It says that the program is on the board.", fail="No board found: do the two buttons once more, then press Load the program again."),
        move("Tap RST once. On your phone open the list of Wi-Fi networks.", tool="phone", test="The list shows Sesame-Controller. Its password is 12345678.", fail="Not there after half a minute: load the program again."),
        move("Pull the USB cable out.", tool="your fingers", care="Never have the USB cable and the battery connected at the same time.")])
    step("sockets", "Solder the socket board", "A small board with three rows of nine pins. All motors plug in here.", (-1, .6, 1.4), "protoboard", [
        move("Saw or snap a piece of 22 x 29 mm from the perforated board, along the holes. The front of the frame is the short side with a notch in the middle. Hold the board on the two screw holes at that end and mark them near one long edge, with a pen.", tool="small saw", parts=["protoboard"], right="Two marks, 25 mm apart. Open them to 2 mm with a drill bit. The edge beside them is the front."),
        move("Break the pin strip into three pieces of nine pins. Push them, short ends first, into three neighbouring rows of holes in the middle of the board and turn it over. Leave a free row of holes behind them and, seen like this with the free row away from you, a free hole at your right-hand end.", tool="your fingers", light=["protoboard"], right="The three strips stand straight and side by side.", fail="They fall out: hold them with tape."),
        move("Solder all 27 pins from below.", tool=iron, light=["protoboard"], right="27 small shiny hills, and no two touch.", fail="Two hills touch: heat them and wipe the solder away with the clean tip."),
        move("Take the rubber off 3 cm of the 22 AWG wire for plus. It is red, or white if you bought white: this guide calls it red. Lay the bare copper along the nine pins of the middle row, from below, and solder it to each. Let 2 mm stand out at your right-hand end, with the pins down and the free row of holes away from you.", tool=iron, light=["protoboard"], right="One wire joins all nine middle pins. This is 5 V."),
        move("Do the same with black wire along the front row, the one without a free row of holes behind it. The ends stand out on the same side.", tool=iron, light=["protoboard"], right="One wire joins all nine front pins. This is GND. The back row, S, stays without a wire."),
        beep("Touch the middle row with one tip and the front row with the other. Then the middle row and each pin of the back row, then the front row and each pin of the back row.", "It never beeps.", "It beeps: solder or a hair of copper touches two rows. Find it and wipe it away. A short here can burn the converter.", light=["protoboard"]),
        move("Lay the board pins up, the row S to the back of the robot. Stick tape in front of the front row, not over the free holes behind S. Write on it, one name for each group of three pins, from the robot's left to its right: R1, R2, L1, L2, R4, R3, L3, L4, 5V IN.", tool="tape and pen", light=["protoboard"], right="The bare ends stand out at 5V IN.")], ("protoboard",))
    sig = []
    for k, n in enumerate(ORDER):
        c = cable(m, f"signal {n}").cores[0]; sig += [wire(m, f"signal {n}", 0, 0, what=f"a {c['color']} wire of 8 cm") | dict(do=f"Push one end of a thin wire of 8 cm into {m.meta['say'][c['a']]}, from above. Turn the board over, solder it there and join it to the S pin beside it with solder."), wire(m, f"signal {n}", 0, 1, what="its other end")]
    step("brain", "Wire the brain to the socket board", "Lay both boards on the table as they will sit in the robot: the brain behind, its USB socket to the back; the socket board in front, both with the side of the chips and pins up. All wires go in from above and are soldered from below. The names are printed on the brain.", (-.6, .7, 1.5), "s2_mini", [
        move("Cut 9 cm of red (or white) and 9 cm of black 22 AWG wire. Take 3 mm of rubber off each end, twist the copper, and wet it with a little solder.", tool="wire stripper, soldering iron", parts=["s2_mini"], right="The ends are silver and stiff.", fail="Copper hairs stand off: twist again."),
        wire(m, "brain power, red", 0, 0), wire(m, "brain power, red", 0, 1, care="VBUS, not 3V3. On 3V3 the brain dies at once."), wire(m, "brain power, black", 0, 0), wire(m, "brain power, black", 0, 1),
        move("Cut eight thin wires (30 AWG) of 8 cm. They are too thin for the stripper: nick the rubber all round with a sharp knife, 2 mm from the end, and pull it off with your nails. Wet the ends with solder. Colours do not matter: finish one wire at both ends before you take the next.", tool="wire stripper, soldering iron", light=["s2_mini", "protoboard"], right="Eight wires with silver ends."),
        *sig,
        beep("For each of the eight tapes R1 to L4, touch the S pin with one tip and its hole on the brain with the other: " + ", ".join(f"{n} to {p}" for n, p in PINS.items()) + ".", "It beeps for each pair.", "No beep: heat that joint again, at both ends."),
        beep("Touch VBUS and GND on the brain.", "No beep that stays.", "Look for solder between two holes and wipe it away. Do not go on before it is silent.")], ("s2_mini",))
    disp = cable(m, "display cable").cores
    step("cover", "Display and switch into the top cover", "", (1, -.7, -.3), "oled", [
        move("Slide the display into the top cover, glass outwards, its four pins up.", tool="your fingers", parts=["top_cover", "oled"], right="Seen from the front, the glass fills the window."),
        screws("Clamp it with two M2x5 screws, only until it no longer moves.", ["scr_oled*"], care="The glass cracks if you force it."),
        move("Lead the two wires of the switch in through the hole at the back and push the switch in until it clicks.", tool="your fingers", parts=["switch"], right="It does not come out when you pull gently."),
        move("Peel off four jumper wires of 20 cm: black, red, green and blue. Cut them at 15 cm, so that one end still has its black socket. Take 2 mm of rubber off the cut ends with a knife and your nails, and wet them with solder.", tool="cutters, wire stripper, soldering iron", light=["oled"], right="Four wires with a socket on one end."),
        *[x for k, c in enumerate(disp) for x in (wire(m, "display cable", k, 0, what=f"the socket of the {c['color']} wire", care="Read the names beside the pins: some displays have GND and VCC the other way round." if k == 0 else None), wire(m, "display cable", k, 1, what="its other end"))],
        beep("Touch 3V3 and GND on the brain.", "No beep that stays.", "Look for solder between two holes and wipe it away.")], ("top_cover", "oled", "switch", "scr_oled*"))
    step("frame", "Frame and battery bay", "", (1, -1, .8), "frame", [
        move("Lay the frame on the table, the battery bay opening down, so that the notch in the middle of one short side points away from you.", tool="your fingers", parts=["frame"], right="The notch is the front. Left and right are the robot's own, as if you sat on its back."),
        move("Push the battery into its bay from below and lead its plug up through the slot.", tool="your fingers", parts=["battery"], right="It clicks past two small lips. Its plug hangs free and touches nothing.", care="Never cut, pierce or squeeze the battery. If it is ever swollen, hot or smells sweet, take it outside and do not use it again.")], ("frame", "battery"))
    step("hipmotors", "Four motors into the frame", "", (1, -1, .9), "servo_R1", [
        *[move(f"Write {h} on the plug of a motor. Lower it into the frame at the {WHO[h].replace(' hip', '')} corner, shaft up and to the outside.", tool="your fingers, tape and pen", parts=[f"servo_{h}"], right="Its ears lie flat and its wire is not squeezed.") for h, _ in hips],
        screws("Fix each with two M2x5 screws. That is eight screws.", [f"scr_{h}_ear*" for h, _ in hips], care="Stop when the head touches: the screw holds in only 2 mm of plastic.")], tuple(x for h, _ in hips for x in (f"servo_{h}", f"scr_{h}_ear*")))
    step("boards", "The boards into the frame", "", (-.8, .8, 1.2), "s2_mini", [
        move("Lay the two boards on the frame, the brain behind with its USB socket to the back, the socket board in front. The top cover lies beside it on its wires.", tool="your fingers", parts=["s2_mini", "protoboard"], right="No solder point touches a screw or a motor."),
        screws("Fix each board with two M2x5 screws.", ["scr_s2_*", "scr_pb*"], care="Turn gently: the boards can crack.")], ("scr_s2_*", "scr_pb*"))
    step("line", "The battery line", "The current runs from the battery through the fuse and the switch to the converter, which makes 5 V of it. The battery stays unplugged until the last test.", (-.9, .9, 1.0), "fuse", [
        move("Take a plug pair with short wires from the bag and find the half that fits the battery's plug. Do not push it in yet.", tool="your fingers", right="It fits only one way round."),
        move("Push it in for a moment and hold its two bare ends apart. Multimeter on 20 V⎓: red tip on the red wire, black tip on the black wire.", tool="multimeter", test="It shows 6.5 to 8.4 V, with no minus sign.", fail="A minus sign: the colours of this plug are the wrong way round. Mark the plus wire with red tape and call that one red from now on. Under 6 V: charge the battery first.", care="The two bare ends must never touch: the battery gives enough current to burn you.", wires=[["battery lead", None]]),
        move("Pull the plug apart again.", tool="your fingers", care="Do not solder one wire while the battery is connected."),
        move("If the fuse holder is one closed loop of wire, cut the loop in the middle and take 8 mm of rubber off both ends. Open it, pull the 10 A fuse out and push a violet 3 A fuse in.", tool="your fingers", parts=["fuse"], right="The number on the fuse is 3.", care="The 10 A fuse is too strong for these wires. Never bridge a fuse with wire."),
        splice("plug to fuse", 1, "the red wire of the new plug"), splice("fuse to switch", 1, "the other wire of the fuse holder"),
        move("Stick the converter with foam tape on the back half of the brain, its thick black part up. Its label tells which side is the input.", tool="foam tape", parts=["buck"], right="IN has two loose wires, OUT has a plug for three pins."),
        splice("switch to converter", 1, "the other wire of the switch"), splice("plug to converter", 1, "the black wire of the new plug"),
        shrink("each of the four joints"),
        beep("Switch on. Touch the two metal contacts in the new plug.", "No beep that stays.", "Two joints touch each other. Pull them apart and cover them better."),
        move("Lay the plug of the converter free on the table. Switch off, push the battery's plug in, switch on. Multimeter on 20 V⎓: red tip into the middle hole of the converter's plug, black tip into the hole of the black or brown wire.", tool="multimeter", test="It shows 4.8 to 5.3 V, with no minus sign.", fail="0 V: is the switch on, the fuse whole, the battery full? A minus sign or more than 5.5 V: do not use this converter.", care="If anything gets hot, smells or smokes, pull the battery's plug apart at once."),
        move(OFF, tool="your fingers"),
        wire(m, "converter output", what="the converter") | dict(right="The red wire is in the middle, the black or brown wire at the front, on the GND side.", fail="Turned round, 5 V would run into the wrong row. Pull it off and turn it.", care="Look twice at the side of the black wire before you switch on.")], ("fuse", "buck"))
    leads = [wire(m, f"lead {n}", what=f"the motor {n}") | dict(right="The brown wire is at the front, on the GND side. The orange wire is at the back, on the S side.", test=None) for n in ORDER]
    step("motors", "Plug the motors in and centre them", "Nothing may be fixed to a shaft yet. The four feet lie beside the frame.", (-.5, .8, 1.3), "servo_plugs", [
        move("Before a motor is plugged in: push the battery's plug in and switch on. Multimeter on 20 V⎓, red tip on the middle pin and black tip on the front pin at the tape L4.", tool="multimeter", test="It shows 4.8 to 5.3 V, and the display shows a face.", fail="No face: look at the four wires of the display. No 5 V: look at the converter's plug.", light=["protoboard"]),
        move(OFF, tool="your fingers"),
        leads[0] | dict(parts=["servo_plugs"]), *leads[1:],
        move("Push the battery's plug in and switch on. Join the Wi-Fi Sesame-Controller with your phone (password 12345678) and open 192.168.4.1. Tap Stand.", tool="phone", test="Every shaft turns to its place and stays there. Try one with two fingers: it pushes back.", fail="A motor stays still: switch off and look at its plug. The robot restarts: the battery is low. A motor hums and gets hot: switch off at once.", care="Keep all eight shafts free. They turn at once.")], ("servo_plugs",))
    step("hipson", "Hip joints on", "The motors hold Stand while you do this.", (1, -1, .9), "femur_R1", [
        move("Press each hip joint on the shaft of its motor, R1 on R1 and so on, with the horn whose toothed hole points down, so that it points outwards at 45 degrees.", tool="your fingers", parts=["femur_*"], right="From above the four hip joints form an X.", fail="A few degrees off is normal, the teeth are coarse. More: pull it off and turn it one tooth."),
        move(OFF, tool="your fingers"),
        screws("One M2.5x6 screw goes into each hip shaft.", ["scr_??_hub"], right="The hip joint has no play."),
        move("Turn each hip slowly by hand through its whole way.", tool="your hands", right="It touches neither the body nor a wire.", fail="It touches the body: take the screw out and pull the joint off. Battery in, switch on, tap Stand, press it on one tooth further, switch off, battery out, screw in again.")], ("scr_[RL][12]_hub",))
    step("legson", "Legs on", "", (1, -1, .4), "foot_R3", [
        move("One foot after the other: pull its plug off the socket board, lead the wire up between hip joint and body, and push the plug back on at the same tape, brown wire to the front. Leave a loose bow at the hip.", tool="your fingers", wires=[[f"lead {f}", None] for _, f in hips], right="You can turn the hip from end to end and no wire pulls tight."),
        move("Set the frame on a cup so that the legs hang free. Push the battery's plug in, switch on, tap Stand, and press each foot on its horn: R3 on R1, R4 on R2, L3 on L1, L4 on L2.", tool="your fingers", parts=[f"foot_{f}" for _, f in hips], right="All four feet point straight down.", fail="One points aside: pull it off and turn it one tooth."),
        move(OFF, tool="your fingers"),
        screws("One M2.5x6 screw goes into the shaft of each foot.", ["scr_[RL][34]_hub"], right="The foot has no play.")], ("scr_[RL][34]_hub",))
    step("coveron", "Top cover on", "", (1, -1, -.7), "top_cover", [
        move("Stick the fuse holder with foam tape on top of the motor plugs lay all wires flat to the middle and tie them loosely.", tool="foam tape, zip ties", light=["fuse"], right="No wire lies on the edge of the frame. The fuse can still be opened."),
        move("Lead the battery's plug and the new plug down through the slot beside the battery, so that both hang out below the frame. Lower the top cover.", tool="your fingers", parts=["top_cover"], right="It lies flat all round.", fail="It stands off: a wire is caught. Lift it and look; never pull it shut with the screws."),
        screws("Four M2x5 screws hold it from below.", ["scr_top*"])], ("scr_top*",))
    step("bottom", "Bottom cover", "", (1, -1, -.7), "bottom_cover", [
        move("Fold the battery's plug and the new plug into the slot beside the battery and lay the bottom cover on.", tool="your fingers", parts=["bottom_cover"], right="It lies flat.", care="The battery's plug stays apart when you store the robot."),
        screws("Two M2x5 screws hold it.", ["scr_bot*"])], ("bottom_cover", "scr_bot*"))
    step("first", "First walk", "Clear a piece of floor. This robot has no sensors and walks off a table.", (1, -1, .6), None, [
        move("Take the bottom cover off, push the battery's plug in, and put the cover back on. Set the robot on the floor and switch on.", tool="Phillips PH0 screwdriver", test="The face appears.", fail="It stays dark: battery full? Fuse whole?"),
        move("Join Sesame-Controller with your phone, open 192.168.4.1 and tap Stand, then Rest.", tool="phone", test="All four legs come up evenly, then it lies down flat.", fail="A leg moves the wrong way: two plugs are swapped. Compare the tapes."),
        move("Hold the up arrow.", tool="phone", test="It walks as long as you hold it. STOP ALL ends any movement.", fail="It restarts while it walks: charge the battery. If that does not help, open Settings on the page and raise Motor Current Delay a little.")])
    at = {k: x.n for k, x, _ in S}
    for i in m.items: i.step = next((x.n for _, x, names in S if any(fnmatch(i.name, p) for p in names)), None) or _lost(i)
    put = {"hip": "hipson", "leg": "legson", "top cover": "coveron", "electronics": "boards"}
    for k, sub in m.meta["subassemblies"].items(): sub["step"] = at[next(v for p, v in put.items() if k.startswith(p))]
    return [x for _, x, _ in S]


AFTER = [("Charging and storing", """This robot does not measure its battery. Stop when it slows down or restarts, and switch it off.
To charge: switch off, take the bottom cover off, pull the battery's plug apart and take the battery out. Charge it only with the charger from the list, plugged into a computer or a plain 5 V USB adapter of 1 to 2 A. Its maker warns of fire with fast phone chargers. Charge it on a stone or metal surface, never alone and never overnight.
Keep the plug apart when you put the robot away."""),
         ("When something is wrong", """Nothing lights up: switch off and measure the battery. Below 6 V it is empty. Then look at the fuse: a broken bridge inside means that two wires touched. Find the place before you put a new one in.
The face stays dark but the Wi-Fi is there: check the display's four wires. SDA goes to 33, SCL to 35.
One leg moves the wrong way or another leg moves instead: its plug sits at the wrong tape.
A leg stands crooked: switch off, undo its middle screw, tap Stand with the joint off and press it on again, one tooth further.
It restarts when it moves: the battery is low, or a joint is stuck. The published design is short of power: with all eight motors pushing hard they want about 6.5 A and the converter gives 3 A.
A motor hums and gets hot: switch off at once. Something blocks that joint."""),
         ("Your own password", "Everyone near you can read the published password. To change it, edit AP_PASS near the top of firmware/sesame/sesame-firmware-main.ino and press Load the program again.")]
