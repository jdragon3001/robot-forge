"""The building instructions of the photo turntable, one action at a time, for someone who has never wired anything."""
from __future__ import annotations
from fnmatch import fnmatch
from ..assembly import Step
from ..moves import move, wire, jumpers
from . import walker_guide as G
from .walker_guide import screws

OFF = "Pull the supply out of the wall before you touch a wire."
UNTRIED = "Nobody has built this machine yet. Its program was tested on a computer only, never on a real board or with a real phone."
HEX = "2.5 mm hex key"


def words(m, Q):
    s = {k: v for k, v in G.words(m, None).items() if k in Q}
    return s | {f"servo_lift.{t}": "the lift motor" for t in ("GND", "V+", "PWM")} | {f"motor.M{k}": "the plate motor" for k in range(1, 6)} | {f"stepper.M{k}": "the white socket of the motor driver" for k in range(1, 6)} | {f"stepper.IN{k}": f"the pin marked IN{k} on the motor driver" for k in range(1, 5)} | {
        f"esp32.GPIO{k}": f"the pin marked {k} on the brain" for k in (1, 2, 10, 13)} | {"stepper.-": "the pin marked - on the motor driver", "stepper.+": "the pin marked + on the motor driver", "jack.+": "the screw marked + on the power socket", "jack.-": "the screw marked - on the power socket"}


def hexed(do, parts, **k): return move(do, tool=HEX, parts=parts, right=k.pop("right", "The screw head lies flat and the part does not wobble."), **k)


def steps(m):
    S = []; hand = "your fingers"; off = move("Switch off and pull the supply out of the wall.", tool=hand, parts=[], care=OFF); down = (1, -1, -.7); lidv = (.8, -.7, 1.2)
    def step(key, title, text, view, focus, moves, items=()): S.append((key, Step(len(S) + 1, title, text, view, focus, moves=moves), items))
    step("ready", "Get ready", "Clear a table and put everything from the parts list on it. Set aside a day; the wiring is about an hour of it.", (1, -1, .7), None, [
        move("Print one roller axle, the arm cap and the post first. Try the axle in a bearing and the cap on the post.", tool="3D printer, fine sandpaper", right="They turn freely. Then print the rest.", fail="Sand the round faces until they do."),
        move("Try the multimeter: turn it to the beeper sign and touch its two metal tips together.", tool="multimeter", right="It beeps. It beeps when electricity can flow from one tip to the other. Later it finds wires that touch and must not.", fail="Black lead in the hole marked COM, red lead in the hole marked V. Then try again.")])
    step("load", "Load the program", "Do this before the brain goes onto its lid. Nothing else is connected to it yet.", (1, -1, .7), None, [
        move("Connect the brain to this computer with the USB-C cable.", tool="USB-C cable with data wires", right="A small light on the brain may come on.", fail="Try another cable: many cables only charge."),
        move("Press the button Load the program below and wait. The first time takes about ten minutes, because the computer fetches the tools for this chip.", tool="this app", flash=True, right="It says that the program is on the board.", test="It shows a Wi-Fi name that begins with Orbit, and a password. Write both down.", fail="No board found: hold the button BOOT on the brain, tap RESET, let BOOT go, then press Load the program again."),
        move("Pull the USB cable out.", tool=hand, care="From now on it is fed by its wall supply. Never have both connected at the same time.")])
    step("power", "The power socket", "The lid is the bottom of the base. All the electronics sit on it, so you wire it flat on the table.", lidv, "jack", [
        move("Lay the lid on the table with its walls and posts up. Turn it as in the picture: the round side with the frame for the power socket is the back.", tool=hand, parts=["lid"], right="The straight side is on the right."),
        move("Read the label of the wall supply.", tool="your eyes", right="It says Output 5 V and 4 A (or 5 A), and its small sign shows the plus in the middle.", care="9 V or 12 V kills every part. The plug would fit all the same."),
        move("Set the power socket into its frame, round hole to the back.", tool=hand, parts=["jack"], right="Its two screws face the middle of the lid."),
        move("Plug the supply into the socket and then into the wall. Turn the multimeter to 20 V⎓. Red tip on the screw marked +, black tip on the screw marked -.", tool="multimeter", test="It shows 4.75 to 5.25 V, with no minus sign.", fail="A minus sign: the supply has its plus outside; do not use it. More than 5.5 V: wrong supply. 0 V: tighten both screws a little and touch the metal again."),
        move("Pull the supply out of the wall and its plug out of the socket.", tool=hand, care=OFF),
        move("Pull a cable tie through the two slots beside the socket and over it, and pull it tight. Cut the end off.", tool="zip tie, cutters", right="The socket does not move.")], ("lid", "jack"))
    step("driver", "Servo board", "The servo board shares out the 5 V and tells the lift motor where to go.", lidv, "driver", [
        move("Lay the servo board on its four posts, green screw block to the middle of the lid.", tool=hand, parts=["driver"], right="Socket 0 is at the end near the brain's rails."),
        screws("Fix it with four M2x6 screws.", ["scr_driver_*"], care="Turn gently: the board can crack."),
        move("Cut 15 cm of the black thick wire. Take 6 mm of rubber off both ends and twist the copper tight.", tool="wire stripper", right="Bright copper, all hairs still there.", fail="If you cut hairs of copper, cut the end off and use the next larger hole of the stripper."),
        wire(m, "power, black", end=0, what="one end of the black wire"), wire(m, "power, black", end=1, what="the other end of the black wire", care="Black goes to -, never to +. The red wire comes later, from the switch.")], ("driver", "scr_driver_*"))
    step("brain", "The brain and its wires", "The thin wires have a small black socket at each end and just push on. Peel them off the ribbon one by one. If your set has other colours, take any: only the two ends matter.", (-.5, -1, 1.2), "esp32", [
        move("Read the names printed on the brain beside its pins and copy both rows onto tape. They will be hidden soon.", tool="tape and pen", right="Two strips of tape, the USB end marked on each. From the USB socket one row is 5V, GND, 3V3, 1, 2, 3, 4, 5, 6 and the other TX, RX, 13, 12, 11, 10, 9, 8, 7.", light=["esp32"]),
        move("Lay the brain on its two rails, pins up, USB socket to the edge of the lid.", tool=hand, parts=["esp32"], right="It lies flat and touches the small wall behind it. Stick each strip beside its own row: turning the board over has swapped left and right."),
        screws("Lay the small bar over the last three pins of each row, so that the pins come up through its slots, and tighten its two M2x6 screws.", ["board_clamp", "scr_esp_*"], right="The brain cannot move."),
        *jumpers(m, "servo board to brain"), *jumpers(m, "data to servo board"),
        move("Check two pins once more: the wire from V+ goes to 5V, the wire from VCC goes to 3V3.", tool="your eyes", right="V+ and VCC sit side by side on the servo board. V+ is 5 V for the motors. VCC is 3.3 V for the electronics.", fail="Move the socket before you plug in.", care="Swapped, 5 V runs into the brain and kills it.", wires=[["servo board to brain", 1], ["servo board to brain", 2]])], ("esp32", "board_clamp", "scr_esp_*"))
    step("stepper", "The motor driver", "This board switches the four coils of the plate motor one after the other. The names stand beside its pins; if they sit elsewhere on your board than in the picture, follow the names.", (-.6, .9, 1.2), "stepper", [
        move("Stick the motor driver into its frame with foam tape, its row of pins IN1 to IN4 to the middle of the lid.", tool="foam tape", parts=["stepper"], right="It lies flat."),
        move("Look at its power pins. A small plastic cap may sit on two pins beside them, marked 5-12V: leave it on.", tool="your eyes", right="Two free pins are marked - and +."),
        *jumpers(m, "motor driver power"), *jumpers(m, "motor driver signals")], ("stepper",))
    step("motor", "Plate motor into the body", "Turn the body upside down on a soft cloth. You fill it from this side.", down, "motor", [
        move("Lay the body upside down.", tool=hand, parts=["body"], right="The straight side is where the post will stand."),
        move("Drop the plate motor in with its shaft pointing down through the middle hole.", tool=hand, parts=["motor", "motor_shaft"], right="Its two ears sit on two posts.", fail="If the ears of your motor are only 32 mm apart, turn it a quarter and use the other two posts."),
        hexed("Drive in two M3x8 screws, but leave them loose by half a turn. You tighten them when the plate is on.", ["scr_motor_*"], right="The motor can still shift a little.")], ("body", "motor", "motor_shaft", "scr_motor_*"))
    step("post", "Post and dark wall", "", down, "post", [
        move("Set the upside-down body on a box or a stack of books that is smaller than the body and higher than the post. Hold the post against the straight side, so that it hangs down beside the box.", tool=hand, parts=["post"], right="Its foot covers four holes. The body stays on the box until the feet are on."), hexed("Drive four M3x12 screws from inside the body.", ["scr_post_*"]),
        move("Hold the black curved wall against the round side.", tool=hand, parts=["cove"], right="It covers the three holes at the back."), hexed("Drive three M3x12 screws from inside the body.", ["scr_cove_*"])], ("post", "cove", "scr_post_*", "scr_cove_*"))
    step("lift", "Lift motor", "", (.8, -1, .5), "servo_lift", [
        move("Lead the plug of the lift motor through the pocket in the post and on through the hole in its foot into the body.", tool="tweezers", wires=[["lift servo lead", None]], right="The plug comes out inside the body.", fail="Turn the plug so that its flat side goes in first."),
        move("Push the motor into its pocket, the end with the wire at the notch.", tool=hand, parts=["servo_lift"], right="Its ears lie flat."), screws("Two M2x8 screws go through its ears.", ["scr_servo_*"])], ("servo_lift", "scr_servo_*"))
    step("wire", "Join lid and body", "Lay the lid beside the upturned body, boards up, close enough that the wires reach. The picture shows the body see-through and in its place on the lid.", (1, -.8, .9), "switch", [
        move("Take the switch. If its two wires end in plugs, cut these off. Take 6 mm of rubber off both ends and twist the copper.", tool="wire stripper", right="It does not matter which wire is which."),
        move("Lead both wires in through the square hole at the front right of the body and push the switch in until it clicks.", tool=hand, parts=["switch"], wires=[["switch wire 1", None], ["switch wire 2", None]], right="It sits flush. Set it to off (O)."),
        wire(m, "switch wire 1", what="one wire of the switch"), wire(m, "switch wire 2", what="the other wire of the switch", care="This screw is +. The black wire sits on the screw beside it. No hair of copper may touch both."),
        move("Turn the multimeter to the beeper and touch the two screws of the servo board's green block, once with the switch off and once with it on.", tool="multimeter", test="No beep that stays. One short beep is fine.", fail="A hair of copper bridges the two screws. Loosen, twist, tighten.", wires=[["switch wire 2", None], ["power, black", None]]),
        wire(m, "plate motor lead", what="the wire of the plate motor"), wire(m, "lift servo lead", what="the wire of the lift motor")], ("switch",))
    step("ask", "Test it open", "", (1, -.8, .9), "driver", [
        move("Look that no part of the lid lies on metal. Plug the supply into the socket and into the wall. Switch on.", tool=hand, right="A light on the motor driver or the brain may come on. Nothing gets hot.", care="If anything gets hot or smells, pull the supply out of the wall at once."),
        move("On your phone join the Wi-Fi that begins with Orbit and open http://192.168.4.1.", tool="phone", right="You see the page of the turntable.", fail="No page: the phone may have gone back to your home Wi-Fi. Join Orbit again and allow a network without internet. No such Wi-Fi: look at the wires on 5V and GND of the brain."),
        move("Open More and press Check the wiring.", tool="phone", test="It says: servo board answers.", fail="Pull the supply out, push the five sockets between servo board and brain down again and compare them with the picture.", wires=[["servo board to brain", None], ["data to servo board", None]]),
        move("Press Turn the plate motor.", tool="phone", test="Four small lights on the motor driver flicker and the flat shaft below the body makes a quarter turn.", fail="It only hums: two of the wires IN1 to IN4 are swapped. Nothing at all: look at + and - of the motor driver.", wires=[["motor driver signals", None], ["motor driver power", None]]),
        move("Press Servo to the middle.", tool="phone", test="The lift motor turns to its middle and holds.", fail="Pull the supply out and turn its plug round. Brown belongs on the GND side.", wires=[["lift servo lead", None]]),
        move("Press Stop.", tool="phone"), off])
    step("close", "Close the base", "", down, "lid", [
        move("Fold the wires flat and lay the lid on the body. The power socket and the brain's USB socket stand in their two openings at the back.", tool=hand, parts=[], light=["lid"], right="The lid lies flat all round.", fail="It stands off: a wire is between lid and body. Never pull it shut with the screws."),
        hexed("Drive in six M3x8 screws.", ["scr_lid_*"])], ("scr_lid_*",))
    step("feet", "Feet", "", down, "foot_0", [move("Leave it upside down. Stick six rubber feet on the lid, two on the tabs that stick out at the straight side and four spread along the round edge.", tool=hand, parts=["foot_*"], right="The two on the tabs carry the arm's weight. No foot covers a screw or a hole."), move("Turn the base the right way up.", tool="both hands")], ("foot_*",))
    step("rollers", "Rollers", "", (1, -1, .9), "roller_0", [move("Push each printed axle through a bearing and lay them in the three slots from above.", tool=hand, parts=["axle_*", "roller_*"], right="The bearings stand a little higher than the slots and turn.")], ("axle_*", "roller_*"))
    step("plate", "Plate", "", (1, -1, .8), "plate", [
        move("Lower the plate on and turn the plate, not the shaft, until its slot drops over the flat shaft.", tool=hand, parts=["plate"], right="It lies on all three bearings.", fail="If the plate can be wiggled round on the shaft, put one strip of tape round the flat of the shaft."),
        move("Tip the base a little and tighten the two motor screws through the holes in the lid.", tool=HEX, right="Set the base level again. Press Turn the plate motor on the page four times: the plate turns evenly all the way round.", care="Do not turn the plate by hand any more: its small gears can break.", light=["scr_motor_*"])], ("plate",))
    step("gear", "Small gear", "", (.8, -1, .3), "pinion", [
        move("Lay the two-arm horn from the lift motor's bag in the small gear.", tool=hand, parts=["horn_lift", "pinion"], right="Both arms lie in their slot."),
        move("Plug in, switch on, open the page, More, and press Servo to the middle.", tool="phone", right="The motor turns to its middle and holds.", care="Keep fingers out of the gears."),
        move("Push gear and horn on the shaft with the gear's marks level.", tool=hand, right="A tooth gap points at the round hole in the post, where the arm's big gear comes later.", fail="Take the nearest tooth of the shaft."),
        screws("Two M2x6 screws go through the gear into the horn.", ["scr_pinion_0", "scr_pinion_1"]), screws("One M2.5x6 screw goes in the middle, into the metal shaft.", ["scr_pinion_c"], right="The gear has no play."), move("Press Stop.", tool="phone"), off], ("horn_lift", "pinion", "scr_pinion_*"))
    step("drum", "Drum on the arm", "", (.8, -1, .4), "drum", [move("Hold the empty drum against the short end of the inner arm.", tool=hand, parts=["inner_arm", "drum"], right="Three holes line up."), hexed("Drive three M3x12 screws from behind.", [f"scr_drum_{k}" for k in range(3)])], ("inner_arm", "drum", "scr_drum_[0-9]"))
    step("fill", "Fill the drum", "", (.6, -1, .5), "drum_lid", [
        move("Weigh your phone with its case.", tool="kitchen scale", right="Look up the grams of shot for that weight under How much steel shot, at the end of this guide."),
        move("Hold the drum flat and pour in that much steel shot.", tool="kitchen scale, cup", parts=["shot"], right="Nothing rolls about on the table."), hexed("Close the lid with three M3x10 screws.", ["drum_lid", "scr_drumlid_*"], right="Shake it: no ball comes out.")], ("shot", "drum_lid", "scr_drumlid_*"))
    step("arm", "Arm on the post", "", (.6, -1, .5), "inner_arm", [move("Point the long end half way up. From the side of the post away from the plate, slide the round axle into the post.", tool="both hands", parts=[], right="The teeth of the two gears slide into each other.", fail="Turn the arm a little, not the small gear.", care="The full drum is heavy: hold the arm. The next step stops it from sliding out, but it can still swing: then lower the drum slowly until it rests.")])
    step("lock", "Lock the arm", "", (1, 1, .6), "arm_cap", [
        hexed("From the plate side, put the round cap on the axle and drive in three M3x12 screws.", ["arm_cap", "scr_cap_*"], right="The arm turns without wobble."), hexed("Put the cover over the gears with two M3x20 screws.", ["gear_cover", "scr_cover_*"], right="No tooth touches it.", view=(.6, -1, .4))], ("arm_cap", "scr_cap_*", "gear_cover", "scr_cover_*"))
    step("outer", "Outer arm", "", (.8, -1, .5), "outer_arm", [hexed("Lay the outer arm against the inner one and join them with three M3x12 screws.", ["outer_arm", "scr_lap_*"])], ("outer_arm", "scr_lap_*"))
    step("cradle", "Phone cradle", "", (.8, -1, .6), "cradle", [move("Push the two M3 nuts into the cradle.", tool=hand, parts=["cradle", "nut_*"], right="They sit flush."), hexed("Screw the cradle to the end of the arm with two M3x12 screws.", ["scr_cradle_*"])], ("cradle", "nut_*", "scr_cradle_*"))
    step("jaw", "Jaw", "", (-.6, -1, .8), "jaw", [hexed("Slide the jaw on from above and start two M3x10 screws into the nuts. Leave them loose.", ["jaw", "scr_jaw_*"], right="The jaw still slides.")], ("jaw", "scr_jaw_*"))
    step("phone", "Phone", "", (.6, 1, .7), "phone", [
        move("Slide the phone into the open end of the cradle, camera end last, screen away from the plate.", tool=hand, parts=["phone"], right="Its camera looks at the middle of the plate."), move("Push the jaw down on the phone and tighten its two screws.", tool=HEX, right="From now on you only slide the phone in and out."),
        move("Let go of the arm slowly.", tool="your hand", test="It stays where you leave it, or sinks slowly.", fail="It drops on the phone's side: add shot. It drops on the drum's side: take shot out. For that, take the phone out, undo the steps back to the drum's lid, and lay the arm down with the lid up before you open it.")], ("phone",))
    step("first", "Arm test", "", (.6, 1, .7), None, [
        move("Use a second phone or a computer for the page; your phone stays in the cradle. Tilt the arm half way up by hand. Plug in, switch on, join Orbit's Wi-Fi, open the page and press Test the arm.", tool="phone", right="It goes to the middle, then slowly a little further.", care="Keep fingers off the gears."),
        move("If the phone end went up, press Yes, it rose. If it went down, press No, it sank.", tool="phone", right="The page now lets you start a scan. See First scan, at the end of this guide.")])
    at = {k: x.n for k, x, _ in S}
    for i in m.items: i.step = next((x.n for _, x, names in S if any(fnmatch(i.name, p) for p in names)), None) or G._lost(i)
    for sub in m.meta["subassemblies"].values(): sub["step"] = at[sub["step"]]
    return [x for _, x, _ in S]


AFTER = [("How much steel shot", "SHOT_TABLE Check: with the power off, the arm should stay where you leave it, or sink slowly."),
         ('Print the marker sheet', 'Print it at 100%, cut it out and lay it on the plate. Measure the printed 100 mm line with a ruler. If it is not 100 mm, type what you measured into the rebuild tool: a 1% wrong print makes a 1% wrong model.'),
         ('First scan', 'Lay the marker sheet and the object on the plate. Pair the phone in the cradle with "Orbit" in its Bluetooth settings. Open its camera, choose 1x, hold a finger on the object until focus and exposure lock. Press "Test the shutter" on the page: the camera must take one picture.\nPress "Start scan". You have 10 seconds; then the arm swings to its lowest place, so keep your hands away. The rig turns, waits until the shaking stops and presses the shutter by itself. The plate must stand quite still before each photo: if a photo is blurred, set "Wait until still" under "More" to 2 seconds. 72 photos take about 4 minutes. Under "More" you can choose 13 photos in a turn instead of 24: 39 photos, under 3 minutes. The page is easiest to use on a second phone or a computer.\nIf the camera does not react to Bluetooth, set the camera\'s own interval timer to 5 seconds, use "Start with timer" under "More", and start the camera\'s timer at the moment the page first says "waiting until still".'),
         ('Turn photos into a model', 'Copy the photos of one scan into an empty folder on your computer. In the robot-forge folder run: uv run --with opencv-contrib-python python -m machines.rig.rebuild.dense <photo folder> <result folder> 100. The last number is the length in mm you measured on the printed 100 mm line. The model is rebuilt.ply, in millimetres, standing on z = 0. It is free and needs no graphics card.'),
         ('What it cannot see', 'The lowest camera looks down by 15 degrees, so places under a belly, a wing or a chin are guessed and come out too full. In our test with a 100 mm owl, on rendered photos, the lowest 20 mm were off by about 1.3 mm on average and the rest by about 0.13 mm. If such a place matters, make a second scan with the object lying on its side. You then get two models: this tool does not join them, so do that by hand in a 3D program such as Blender.'),
         ('Light', 'Use two soft lamps, no flash and no sun. The lamps stand still. Shiny or clear things do not work: dust them with dry shampoo or chalk first.'),
         ('If it does not work', 'Plate slips: the motor shaft is not in its slot. Arm buzzes: change the shot in the drum by 50 g. No photos: press "Test the shutter"; "no phone, or busy" means that the phone is not paired. Arm goes the wrong way: "Arm goes the wrong way?" under "More". No answer from the page: the phone has left Orbit\'s Wi-Fi.')]
