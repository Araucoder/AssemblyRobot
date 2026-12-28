# SPDX-License-Identifier: LGPL-2.1-or-later
"""Pruebas del modelo de robot. Se ejecutan dentro de FreeCAD con tests/run_tests.py.

Las cinemáticas se comprueban moviendo el ensamblaje con el solver de Assembly y comparando la
posición de cada pieza con la que da el robot exportado para los mismos valores.
"""

import math
import os
import tempfile
import unittest
from unittest import mock
import xml.etree.ElementTree as ET

import FreeCAD as App
import Part
from helpers import (
    V, Rot, addBox, addJoint, forward, ground, mobileRobot, newAssembly, plc, simulate,
)  # fmt: skip

from freecad.assemblyrobot import (
    ExportPackage, ExportURDF, MassProperties, MoveItFiles, NavigationFiles, RobotCheck,
    RobotItems, RobotModel, Worlds,
)  # fmt: skip
from freecad.assemblyrobot import JointRobotProperties as Settings
from freecad.assemblyrobot.UtilsRobot import RobotError

TILTED = App.Placement(V(110, 10, 20), Rot(V(1, 2, 0.5), 50))


class Base(unittest.TestCase):
    def setUp(self):
        self.doc = App.newDocument("TestRobot")
        self.asm, self.group = newAssembly(self.doc)

    def tearDown(self):
        App.closeDocument(self.doc.Name)

    def parts(self):
        base = addBox(self.asm, "Base", (400, 200, 10), plc(-150, 0, 0))
        a = addBox(self.asm, "ArmA", (20, 20, 10), plc(0, 0, 20))
        b = addBox(self.asm, "ArmB", (30, 20, 10), plc(100, 0, 20))
        self.doc.recompute()
        ground(self.group, base)
        return base, a, b

    def build(self, **kwargs):
        self.doc.recompute()
        return RobotModel.buildRobot(self.asm, **kwargs)

    def assertSamePose(self, first, second, text=""):
        self.assertLess((first.Base - second.Base).Length, 1e-3, text)
        self.assertLess((first.Rotation.inverted() * second.Rotation).Angle, 1e-5, text)

    def checkMotion(self, motions, values):
        """motions mueve el solver y values son los mismos movimientos en el robot."""
        model = self.build()
        start = {c: c.obj.Placement for link in model.links for c in link.components}
        code, frames = simulate(self.asm, motions)
        self.assertEqual(code, 0)
        self.asm.updateForFrame(frames - 1)
        named = {}
        for joint in model.movableJoints():
            if joint.source.Name in values:
                # Si la unión movida sigue a otra, se calcula el valor de su maestra.
                master, factor = joint.mimic or (joint, 1.0)
                named[master.name] = values[joint.source.Name] / factor
        poses = forward(model, named)
        moved = 0
        for link in model.links:
            for component in link.components:
                expected = poses[link] * link.frame.inverse() * start[component]
                self.assertSamePose(expected, component.obj.Placement, component.obj.Name)
                moved += (component.obj.Placement.Base - start[component].Base).Length > 0.1
        self.assertGreater(moved, 0)
        return model


class TestKinematics(Base):
    def test_revolute_both_directions(self):
        for reverse in (False, True):
            with self.subTest(reverse=reverse):
                self.tearDown()
                self.setUp()
                base, a, _ = self.parts()
                pair = (a, base) if reverse else (base, a)
                joint = addJoint(self.group, "Revolute", *pair, TILTED)
                self.checkMotion([(joint, "Angular", "0.7*time")], {joint.Name: 0.7})

    def test_slider_both_directions(self):
        for reverse in (False, True):
            with self.subTest(reverse=reverse):
                self.tearDown()
                self.setUp()
                base, a, _ = self.parts()
                pair = (a, base) if reverse else (base, a)
                joint = addJoint(self.group, "Slider", *pair, TILTED)
                self.checkMotion([(joint, "Linear", "15*time")], {joint.Name: 15.0})

    def test_chain(self):
        base, a, b = self.parts()
        first = addJoint(self.group, "Revolute", base, a, plc(10, 10, 20))
        second = addJoint(self.group, "Revolute", b, a, TILTED)
        self.checkMotion(
            [(first, "Angular", "0.5*time"), (second, "Angular", "-0.8*time")],
            {first.Name: 0.5, second.Name: -0.8},
        )

    def test_moved_assembly(self):
        self.asm.Placement = App.Placement(V(5, 60, 7), Rot(V(1, 1, 0), 40))
        base, a, _ = self.parts()
        joint = self.group.newObject("App::FeaturePython", "Rev")
        import JointObject

        JointObject.Joint(joint, 1)
        joint.Detach1 = joint.Detach2 = True
        joint.Placement1 = base.Placement.inverse() * TILTED
        joint.Placement2 = a.Placement.inverse() * TILTED
        joint.Reference1, joint.Reference2 = (base, ["Face1", "Vertex1"]), (a, ["Face1", "Vertex1"])
        model = self.build()
        self.assertSamePose(model.movableJoints()[0].frame, TILTED)

    def coupling(self, kind, flip, swapped):
        base, a, b = self.parts()
        frameA = plc(10, 10, 20)
        frameB = plc(110, 10, 20)
        if kind == "RackPinion":
            frameB = App.Placement(V(110, 10, 20), Rot(V(1, 0, 0), -90))
        linear = kind in ("RackPinion", "Screw")
        ja = addJoint(self.group, "Revolute", base, a, frameA)
        pair = (b, base) if swapped else (base, b)
        addJoint(self.group, "Slider" if linear else "Revolute", *pair, frameB)
        other = App.Placement(frameB.Base, Rot(V(1, 0, 0), 180) * frameB.Rotation)
        other = other if flip else frameB
        args = (b, a, other, frameA) if swapped else (a, b, frameA, other)
        link = addJoint(self.group, kind, *args)
        link.Distance, link.Distance2 = 10, 20
        model = self.checkMotion([(ja, "Angular", "0.5*time")], {ja.Name: 0.5})
        self.assertEqual(sum(j.mimic is not None for j in model.joints), 1)

    def test_couplings(self):
        for kind in ("Gears", "Belt", "RackPinion", "Screw"):
            for flip in (False, True):
                for swapped in (False, True):
                    with self.subTest(kind=kind, flip=flip, swapped=swapped):
                        self.tearDown()
                        self.setUp()
                        self.coupling(kind, flip, swapped)


class TestTree(Base):
    def test_limits_are_relative_to_current_pose(self):
        base, a, _ = self.parts()
        frame = plc(10, 10, 20)
        turned = plc(10, 10, 20, angle=30)
        joint = addJoint(self.group, "Revolute", base, a, frame, turned)
        # Con conectores ya girados 30 grados, los límites -90..90 pasan a ser -120..60.
        joint.EnableAngleMin = joint.EnableAngleMax = True
        joint.AngleMin, joint.AngleMax = -90, 90
        model = RobotModel.buildRobot(self.asm)
        result = model.movableJoints()[0]
        self.assertEqual(result.kind, "revolute")
        self.assertAlmostEqual(math.degrees(result.lower), -120, 4)
        self.assertAlmostEqual(math.degrees(result.upper), 60, 4)

    def test_rigid_parts_merge_or_stay(self):
        base, a, b = self.parts()
        addJoint(self.group, "Revolute", base, a, plc(10, 10, 20))
        addJoint(self.group, "Fixed", a, b, plc(50, 10, 20))
        merged = self.build()
        self.assertEqual(len(merged.links), 2)
        self.assertEqual(len(merged.links[1].components), 2)
        apart = self.build(mergeRigid=False)
        self.assertEqual(len(apart.links), 3)
        self.assertEqual([j.kind for j in apart.joints].count("fixed"), 1)
        forward(apart, {})

    def test_loop_is_reported(self):
        base, a, b = self.parts()
        for pair in ((base, a), (a, b), (b, base)):
            addJoint(self.group, "Revolute", *pair, plc(50, 10, 20))
        model = self.build()
        self.assertEqual(len(model.movableJoints()), 2)
        self.assertTrue(any("cierra un lazo" in text for _, text in model.messages))

    def test_loose_part_is_reported(self):
        self.parts()
        model = self.build()
        self.assertEqual(sum("no está conectado" in t for _, t in model.messages), 2)

    def test_ball_and_cylindrical(self):
        base, a, b = self.parts()
        addJoint(self.group, "Ball", base, a, plc(10, 10, 20))
        addJoint(self.group, "Cylindrical", a, b, plc(100, 10, 20))
        model = self.build()
        kinds = [j.kind for j in model.movableJoints()]
        self.assertEqual(kinds.count("continuous"), 4)
        self.assertEqual(kinds.count("prismatic"), 1)
        forward(model, {})


class TestMassAndExport(Base):
    def repeated(self):
        """Un mismo App::Part, con una caja descentrada, repetido dentro de otro App::Part."""
        part = self.doc.addObject("App::Part", "Inner")
        box = addBox(part, "InnerBox", (20, 10, 10), plc(5, 0, 0))
        outer = self.doc.addObject("App::Part", "Outer")
        for index, y in enumerate((0, 50)):
            link = outer.newObject("App::Link", f"Copy{index}")
            link.LinkedObject = part
            link.Placement = plc(0, y, 0)
        for index, x in enumerate((0, 100)):
            link = self.asm.newObject("App::Link", f"Module{index}")
            link.LinkedObject = outer
            link.Placement = plc(x, 0, 0)
        return box

    def test_repeated_parts_are_all_counted(self):
        self.repeated()
        self.asm.Placement = App.Placement(V(0, 0, 7), Rot(V(0, 1, 0), 25))
        model = self.build()
        model.computeMasses()
        for link in model.links:
            self.assertEqual(len(link.leaves), 2)
            self.assertAlmostEqual(link.mass.mass, 0.004, 9)
            if MassProperties.isNativeAvailable():
                self.assertEqual(link.mass.source, "Std_MassProperties")
        total = MassProperties.computeFromShapes(
            [(leaf.shape, leaf.density) for link in model.links for leaf in link.leaves]
        )
        self.assertAlmostEqual(total.com.x, 65, 6)
        self.assertAlmostEqual(total.com.y, 30, 6)

    def test_box_inertia(self):
        base = addBox(self.asm, "Block", (100, 200, 300))
        ground(self.group, base)
        model = self.build()
        model.computeMasses()
        data = model.base.localMass()
        self.assertAlmostEqual(data.mass, 6.0, 9)
        self.assertAlmostEqual(data.inertia[0][0] * 1e-6, 6 / 12 * (0.2**2 + 0.3**2), 9)
        self.assertAlmostEqual(data.inertia[1][1] * 1e-6, 6 / 12 * (0.1**2 + 0.3**2), 9)

    def test_boolean_inputs_are_not_counted(self):
        part = self.asm.newObject("App::Part", "Drilled")
        outer = addBox(part, "Solid", (20, 20, 20))
        inner = addBox(part, "Hole", (10, 10, 20))
        cut = part.newObject("Part::Cut", "Cut")
        cut.Base, cut.Tool = outer, inner
        self.doc.recompute()
        model = self.build()
        self.assertEqual([leaf.obj for leaf in model.base.leaves], [cut])

    def test_link_array_elements(self):
        source = self.doc.addObject("Part::Box", "Source")
        array = self.asm.newObject("App::Link", "Array")
        array.LinkedObject = source
        array.ElementCount = 3
        self.doc.recompute()
        model = self.build()
        self.assertEqual(sum(len(link.leaves) for link in model.links), 3)

    def test_document_is_left_untouched(self):
        self.parts()
        before = [o.Name for o in self.doc.Objects]
        self.build().computeMasses()
        self.assertEqual([o.Name for o in self.doc.Objects], before)

    def makeRobot(self):
        base, a, b = self.parts()
        first = addJoint(self.group, "Revolute", base, a, plc(10, 10, 20), label="Hombro")
        first.EnableAngleMin = first.EnableAngleMax = True
        first.AngleMin, first.AngleMax = -90, 45
        Settings.ensureProperties(first)
        first.RobotEffort = 33.0
        addJoint(self.group, "Slider", a, b, TILTED, label="Codo")
        model = self.build(name="Mi Robot ñ")
        model.computeMasses()
        return model

    def test_urdf_content(self):
        model = self.makeRobot()
        with tempfile.TemporaryDirectory() as folder:
            options = ExportURDF.ExportOptions(gazebo="gz")
            path, written = ExportPackage.exportPackage(model, options, folder)
            root = ET.parse(os.path.join(path, "urdf", "mi_robot_n.urdf")).getroot()
            for mesh in root.iter("mesh"):
                name = mesh.get("filename").replace("package://mi_robot_n_description/", "")
                self.assertIn(name, written)
                self.assertGreater(os.path.getsize(os.path.join(path, name)), 84)
        shoulder = root.find("joint[@name='hombro']")
        self.assertEqual(shoulder.find("limit").get("effort"), "33")
        self.assertAlmostEqual(float(shoulder.find("limit").get("upper")), math.pi / 4 + ExportURDF.LIMIT_MARGIN, 6)
        self.assertEqual(shoulder.find("origin").get("xyz"), "0.01 0.01 0.02")
        self.assertIsNotNone(root.find("ros2_control"))

    def test_urdf_forward_kinematics(self):
        """Las posiciones calculadas solo con el texto URDF son las del modelo."""
        base, a, b = self.parts()
        addJoint(self.group, "Revolute", base, a, TILTED)
        addJoint(self.group, "Slider", b, a, plc(100, 10, 20, (1, 1, 0), 35))
        addJoint(self.group, "Screw", a, b, TILTED, TILTED)
        model = self.build()
        model.computeMasses()
        meshes = {link: {"visual": [], "collision": "x.stl"} for link in model.links}
        root = ET.fromstring(
            ExportURDF.makeUrdf(model, ExportURDF.ExportOptions(), meshes).encode()
        )
        joints = model.movableJoints()
        values = {j.name: (0.4 if not j.linear else 12.0) for j in joints if not j.mimic}
        expected = forward(model, values)

        def numbers(text):
            return [float(v) for v in text.split()]

        poses = {"world": App.Placement()}
        for element in root.findall("joint"):  # el exportador escribe primero los padres
            origin = element.find("origin")
            r, p, y = (math.degrees(v) for v in numbers(origin.get("rpy")))
            turn = Rot(V(0, 0, 1), y) * Rot(V(0, 1, 0), p) * Rot(V(1, 0, 0), r)
            pose = App.Placement(V(*numbers(origin.get("xyz"))) * 1000, turn)
            name, mimic = element.get("name"), element.find("mimic")
            q = values.get(name, 0.0) * (0.001 if element.get("type") == "prismatic" else 1)
            if mimic is not None:
                q = values[mimic.get("joint")] * float(mimic.get("multiplier"))
            if element.get("type") == "prismatic":
                pose *= App.Placement(V(*numbers(element.find("axis").get("xyz"))) * q * 1000, Rot())
            elif element.get("type") != "fixed":
                axis = V(*numbers(element.find("axis").get("xyz")))
                pose *= App.Placement(V(), Rot(axis, math.degrees(q)))
            parent = element.find("parent").get("link")
            poses[element.find("child").get("link")] = poses[parent] * pose
        for link in model.links:
            self.assertSamePose(poses[link.name], expected[link], link.name)

    def test_package_name_avoids_robot_description(self):
        self.assertEqual(ExportPackage.packageName("Brazo"), "brazo_description")
        for name in ("robot", "Brazo Robot", "robot_description", "mi robot description 2"):
            self.assertNotIn("robot_description", ExportPackage.packageName(name))
        self.assertEqual(ExportPackage.packageName("Brazo Robot"), "brazo_robot_model")

    def test_rpy_round_trip(self):
        for rotation in (Rot(V(1, 2, 3), 77), Rot(V(0, 1, 0), 90), Rot(V(0, 1, 0), -90), Rot()):
            r, p, y = (math.degrees(v) for v in ExportURDF.rpy(rotation))
            again = Rot(V(0, 0, 1), y) * Rot(V(0, 1, 0), p) * Rot(V(1, 0, 0), r)
            self.assertLess((again.inverted() * rotation).Angle, 1e-6)


class TestMobileRobot(unittest.TestCase):
    def setUp(self):
        self.doc = App.newDocument("TestMobile")

    def tearDown(self):
        App.closeDocument(self.doc.Name)

    def test_drive_is_measured(self):
        for yaw in (0, 90, 215):
            for swapped in (False, True):
                with self.subTest(yaw=yaw, swapped=swapped):
                    self.tearDown()
                    self.setUp()
                    assembly, _, _, _, joints = mobileRobot(self.doc, yaw, swapped)
                    RobotItems.createDrive(assembly, joints[:1], joints[1:])
                    self.doc.recompute()
                    model = RobotModel.buildRobot(assembly)
                    self.assertEqual(model.errors, [])
                    drive = model.drive
                    self.assertAlmostEqual(drive.radius, 50, 2)
                    self.assertAlmostEqual(drive.separation, 230, 2)
                    expected = plc(angle=yaw) * plc(50, 0, 0)
                    self.assertLess((drive.footprint.Base - expected.Base).Length, 0.01)
                    turn = expected.Rotation.inverted() * drive.footprint.Rotation
                    self.assertLess(turn.Angle, 1e-4)
                    left = drive.footprint.Rotation.multVec(V(0, 1, 0))
                    for joint in drive.joints:
                        self.assertGreater(joint.worldAxis().dot(left), 0.999)

    def test_swapping_sides_reverses_forward(self):
        assembly, _, _, _, joints = mobileRobot(self.doc)
        RobotItems.createDrive(assembly, joints[1:], joints[:1])
        drive = RobotModel.buildRobot(assembly).drive
        self.assertLess(drive.footprint.Rotation.multVec(V(1, 0, 0)).x, -0.999)

    def test_flipped_wheel_keeps_couplings(self):
        """Una rueda que se invierte arrastra igual a las uniones que la siguen."""
        assembly, chassis, wheels, _, joints = mobileRobot(self.doc)
        gear = assembly.newObject("Part::Cylinder", "Encoder")
        gear.Placement = App.Placement(V(-20, -90, 50), Rot(V(1, 0, 0), 90))
        self.doc.recompute()
        group = joints[0].getParentGroup()
        addJoint(group, "Revolute", chassis, gear, gear.Placement)
        gears = addJoint(group, "Gears", wheels[1], gear, wheels[1].Placement, gear.Placement)
        gears.Distance, gears.Distance2 = 20, 10
        values = {"ejeruedader": 0.3}
        before = forward(RobotModel.buildRobot(assembly), values)
        RobotItems.createDrive(assembly, joints[:1], joints[1:])
        after = forward(RobotModel.buildRobot(assembly), {"ejeruedader": -0.3})
        first = {link.name: pose for link, pose in before.items()}
        second = {link.name: pose for link, pose in after.items()}
        self.assertTrue(first["encoder"].isSame(second["encoder"], 1e-6))

    def test_bad_drives_are_errors(self):
        assembly, _, _, _, joints = mobileRobot(self.doc)
        drive = RobotItems.createDrive(assembly, joints, [])
        self.assertTrue(RobotModel.buildRobot(assembly).errors)
        drive.LeftWheels = drive.RightWheels = joints[:1]
        self.assertTrue(RobotModel.buildRobot(assembly).errors)

    def test_frame_follows_its_part(self):
        for assemblyPlacement in (App.Placement(), App.Placement(V(5, 6, 7), Rot(V(1, 1, 0), 30))):
            assembly, chassis, _, _, _ = mobileRobot(self.doc)
            assembly.Placement = assemblyPlacement
            position = App.Placement(V(80, 0, 100), Rot(V(0, 0, 1), 15))
            item = RobotItems.createFrame(assembly, RobotItems.LIDAR, chassis, position)
            self.doc.recompute()
            self.assertTrue(item.Position.isSame(position, 1e-6))
            frame = RobotModel.buildRobot(assembly).frames[0]
            self.assertTrue(frame.placement.isSame(position, 1e-6))
            move = plc(10, 20, 30, angle=40)
            chassis.Placement = move * chassis.Placement
            self.doc.recompute()
            self.assertTrue(item.Position.isSame(move * position, 1e-6))
            self.tearDown()
            self.setUp()

    def test_own_friction_splits_the_link(self):
        assembly, _, _, caster, _ = mobileRobot(self.doc)
        self.assertEqual(len(RobotModel.buildRobot(assembly).links), 3)
        RobotItems.setContactFriction(caster, 0.01)
        model = RobotModel.buildRobot(assembly)
        self.assertEqual({link.name: link.friction for link in model.links}["ruedaloca"], 0.01)
        self.assertEqual([j.kind for j in model.joints].count("fixed"), 1)
        RobotItems.setContactFriction(caster, None)
        self.assertEqual(len(RobotModel.buildRobot(assembly).links), 3)

    def test_dragging_support_is_reported(self):
        assembly, _, _, caster, joints = mobileRobot(self.doc)
        RobotItems.createDrive(assembly, joints[:1], joints[1:])
        for value, expected in ((None, True), (0.8, True), (0.01, False)):
            RobotItems.setContactFriction(caster, value)
            messages = RobotModel.buildRobot(assembly).messages
            self.assertEqual(any("frenará" in text for _, text in messages), expected)

    def test_repeated_topic_is_error(self):
        assembly, chassis, _, _, _ = mobileRobot(self.doc)
        for _ in range(2):
            RobotItems.createFrame(assembly, RobotItems.IMU, chassis, App.Placement())
        model = RobotModel.buildRobot(assembly)
        self.assertEqual(len({f.name for f in model.frames}), 2)
        self.assertTrue(any("mismo tópico" in text for text in model.errors))

    def test_items_survive_saving(self):
        assembly, chassis, _, _, joints = mobileRobot(self.doc)
        RobotItems.createDrive(assembly, joints[:1], joints[1:])
        RobotItems.createFrame(assembly, RobotItems.CAMERA, chassis, plc(100, 0, 80))
        self.doc.recompute()
        with tempfile.TemporaryDirectory() as folder:
            path = os.path.join(folder, "movil.FCStd")
            self.doc.saveAs(path)
            App.closeDocument(self.doc.Name)
            self.doc = App.openDocument(path)
            loaded = [o for o in self.doc.Objects if o.isDerivedFrom("Assembly::AssemblyObject")]
            model = RobotModel.buildRobot(loaded[0])
            self.assertIsNotNone(model.drive)
            self.assertEqual(model.frames[0].kind, RobotItems.CAMERA)

    def test_export_is_a_single_tree(self):
        assembly, chassis, _, caster, joints = mobileRobot(self.doc)
        RobotItems.createDrive(assembly, joints[:1], joints[1:])
        RobotItems.setContactFriction(caster, 0.01)
        for index, kind in enumerate(RobotItems.KIND_LABELS):
            RobotItems.createFrame(assembly, kind, chassis, plc(100, 0, 100 + index))
        model = RobotModel.buildRobot(assembly, "movil")
        model.computeMasses()
        self.assertEqual(model.errors, [])
        with tempfile.TemporaryDirectory() as folder:
            options = ExportURDF.ExportOptions(gazebo="gz")
            path, written = ExportPackage.exportPackage(model, options, folder)
            root = ET.parse(os.path.join(path, "urdf", "movil.urdf")).getroot()
            with open(os.path.join(path, "config", "controllers.yaml"), encoding="utf-8") as file:
                controllers = file.read()
        for name in ("config/bridge.yaml", "worlds/sensors.sdf", "rviz/gazebo.rviz"):
            self.assertIn(name, written)
        links = {e.get("name") for e in root.findall("link")}
        children = [e.find("child").get("link") for e in root.findall("joint")]
        self.assertEqual(len(children), len(set(children)))
        self.assertEqual(links - set(children), {"base_footprint"})
        self.assertEqual(len(root.findall("gazebo/sensor")), 4)
        self.assertEqual(len(root.findall("link/collision/geometry/cylinder")), 2)
        self.assertIsNotNone(root.find("link[@name='ruedaloca']/collision/geometry/sphere"))
        self.assertNotIn("meshes/collision/ruedaloca.stl", written)
        self.assertIn("wheel_radius: 0.05", controllers)
        self.assertIn("wheel_separation: 0.23", controllers)
        self.assertNotIn("joint_trajectory_controller", controllers)


    def test_real_mass_and_extra_mass(self):
        assembly, chassis, _, caster, _ = mobileRobot(self.doc)
        before = RobotModel.buildRobot(assembly).base.quickMass()
        RobotItems.setRealMass(chassis, 500.0)
        model = RobotModel.buildRobot(assembly)
        casterMass = 4 / 3 * math.pi * 20**3 * 1e-6
        self.assertAlmostEqual(model.base.quickMass().mass, 0.5 + casterMass, 6)
        self.assertNotAlmostEqual(before.mass, model.base.quickMass().mass, 2)
        self.assertFalse(any("Chasis" in t and "densidad" in t for _, t in model.messages))
        RobotItems.setRealMass(chassis, None)
        item = RobotItems.createFrame(assembly, RobotItems.MASS, chassis, plc(100, 20, 30, angle=30))
        item.Mass, item.SizeX, item.SizeY, item.SizeZ = 250.0, 60, 40, 20
        self.doc.recompute()
        model = RobotModel.buildRobot(assembly)
        self.assertEqual(model.frames, [])
        # Tiene que dar lo mismo que modelar la caja con esa densidad.
        box = Part.makeBox(60, 40, 20, V(-30, -20, -10))
        box.Placement = plc(100, 20, 30, angle=30)
        items = [(leaf.shape, leaf.density) for leaf in model.base.leaves]
        expected = MassProperties.computeFromShapes(items + [(box, 0.25 / 48000)])
        self.assertLess(MassProperties.difference(model.base.quickMass(), expected), 1e-6)

    def test_collision_shapes(self):
        assembly, chassis, _, caster, _ = mobileRobot(self.doc)
        rod = assembly.newObject("Part::Cylinder", "Barra")
        rod.Radius, rod.Height = 8, 120
        rod.Placement = App.Placement(V(0, 0, 100), Rot(V(1, 1, 0), 70))
        self.doc.recompute()
        addJoint(chassis.getParentGeoFeatureGroup().Group[0], "Fixed", chassis, rod, plc(0, 0, 100))
        expected = {
            None: {"mesh": 1}, "cylinder": {"mesh": 1, "cylinder": 1},
            "sphere": {"mesh": 1, "sphere": 1}, "none": {"mesh": 1}, "box": {"mesh": 1, "box": 1},
        }  # fmt: skip
        for shape, kinds in expected.items():
            RobotItems.setCollisionShape(rod, shape)
            model = RobotModel.buildRobot(assembly, "movil")
            model.computeMasses()
            with tempfile.TemporaryDirectory() as folder:
                path, _ = ExportPackage.exportPackage(model, ExportURDF.ExportOptions(), folder)
                root = ET.parse(os.path.join(path, "urdf", "movil.urdf")).getroot()
            found = {}
            for collision in root.findall("link[@name='base_link']/collision"):
                geometry = collision.find("geometry")[0]
                found[geometry.tag] = found.get(geometry.tag, 0) + 1
                if geometry.tag == "cylinder":
                    self.assertAlmostEqual(float(geometry.get("radius")), 0.008, 5)
                    self.assertAlmostEqual(float(geometry.get("length")), 0.12, 5)
                    xyz = [float(v) * 1000 for v in collision.find("origin").get("xyz").split()]
                    self.assertLess((V(*xyz) - rod.Shape.CenterOfMass).Length, 0.01)
            self.assertEqual(found, kinds, shape)

    def test_prepare_fixes_a_flipped_robot(self):
        for axis, angle in (((1, 0, 0), 180), ((0, 1, 0), 180), ((0, 1, 0), 90), ((1, 1, 0), 0)):
            with self.subTest(axis=axis, angle=angle):
                self.tearDown()
                self.setUp()
                assembly, chassis, wheels, caster, joints = mobileRobot(self.doc)
                turn = App.Placement(V(), Rot(V(*axis), angle))
                for part in (chassis, *wheels, caster):
                    part.Placement = turn * part.Placement
                self.doc.recompute()
                titles = [i.title for i in RobotCheck.checkRobot(assembly)]
                self.assertEqual(any("El robot está" in t for t in titles), angle != 0, titles)
                for _ in range(4):
                    fixes = [i.fix for i in RobotCheck.checkRobot(assembly) if i.fix]
                    for fix in fixes:
                        fix()
                    if not fixes:
                        break
                self.assertFalse(fixes)
                self.assertLess(caster.Shape.BoundBox.ZMax, chassis.Shape.BoundBox.ZMin + 1e-3)
                self.assertEqual(RobotItems.contactFriction(caster), RobotCheck.SUPPORT_FRICTION)
                model = RobotModel.buildRobot(assembly)
                self.assertEqual(model.errors, [])
                back = model.drive.footprint.inverse().multVec(caster.Placement.Base)
                self.assertLess(back.x, -100)  # el apoyo queda detrás

    def test_prepare_keeps_the_forward_direction(self):
        """Al ponerlo de pie, avanza hacia el mismo extremo del chasis que antes."""
        assembly, chassis, wheels, caster, joints = mobileRobot(self.doc)
        for part in (chassis, *wheels, caster):
            part.Placement = App.Placement(V(), Rot(V(1, 0, 0), 180)) * part.Placement
        RobotItems.createDrive(assembly, joints[:1], joints[1:])
        self.doc.recompute()

        def forwardInChassis():
            drive = RobotModel.buildRobot(assembly).drive
            forward = drive.footprint.Rotation.multVec(V(1, 0, 0))
            return chassis.Placement.Rotation.inverted().multVec(forward)

        before = forwardInChassis()
        [i for i in RobotCheck.checkRobot(assembly) if "boca abajo" in i.title][0].fix()
        self.assertLess((forwardInChassis() - before).Length, 1e-4)

    def test_prepare_replaces_a_ball_caster(self):
        assembly, chassis, _, caster, _ = mobileRobot(self.doc)
        joint = assembly.Group[0].Group[-1]
        self.assertEqual(joint.JointType, "Fixed")
        joint.JointType = "Ball"
        self.doc.recompute()
        issue = [i for i in RobotCheck.checkRobot(assembly) if "rótula" in i.title][0]
        before = App.Vector(caster.Placement.Base)
        issue.fix()
        self.assertEqual(joint.JointType, "Fixed")
        self.assertLess((caster.Placement.Base - before).Length, 1.0)

    def test_prepare_reports_missing_support_and_balance(self):
        assembly, chassis, _, caster, _ = mobileRobot(self.doc)
        RobotItems.createFrame(assembly, RobotItems.MASS, chassis, plc(90, 0, 80)).Mass = 90000.0
        self.doc.recompute()
        titles = [i.title for i in RobotCheck.checkRobot(assembly)]
        self.assertIn("El robot puede volcar", titles)
        self.doc.removeObject(assembly.Group[0].Group[-1].Name)
        self.doc.removeObject(caster.Name)
        titles = [i.title for i in RobotCheck.checkRobot(assembly)]
        self.assertIn("Falta un apoyo", titles)

    def test_tilted_lidar_sees_the_floor(self):
        assembly, chassis, _, caster, joints = mobileRobot(self.doc)
        RobotItems.createDrive(assembly, joints[:1], joints[1:])
        lidar = RobotItems.createFrame(assembly, RobotItems.LIDAR, chassis, plc(50, 0, 120))
        self.doc.recompute()
        self.assertEqual(RobotCheck.lidarFloorWarnings(RobotModel.buildRobot(assembly)), [])
        caster.Radius = 15  # el apoyo queda 5 mm en el aire
        self.doc.recompute()
        # Baja 5 mm a 210 mm del eje: 1.36°. A 120 mm de altura ve el suelo a unos 5 m.
        (_, detail), = RobotCheck.lidarFloorWarnings(RobotModel.buildRobot(assembly))
        self.assertIn("1.4°", detail)
        self.assertIn("5.0 m", detail)
        lidar.MaxRange = 4000
        self.assertEqual(RobotCheck.lidarFloorWarnings(RobotModel.buildRobot(assembly)), [])

    def test_navigation_files(self):
        assembly, chassis, _, _, joints = mobileRobot(self.doc)
        RobotItems.createDrive(assembly, joints[:1], joints[1:])
        options = ExportURDF.ExportOptions(gazebo="gz", navigation=True)
        with tempfile.TemporaryDirectory() as folder:
            model = RobotModel.buildRobot(assembly, "movil")
            model.computeMasses()
            with self.assertRaises(RobotError):  # sin LiDAR
                ExportPackage.exportPackage(model, options, folder)
            self.assertEqual(os.listdir(folder), [])
            RobotItems.createFrame(assembly, RobotItems.LIDAR, chassis, plc(0, 0, 120))
            model = RobotModel.buildRobot(assembly, "movil")
            model.computeMasses()
            _, written = ExportPackage.exportPackage(model, options, folder)
        for name in ("config/nav2.yaml", "config/slam.yaml", "launch/navigation.launch.py"):
            self.assertIn(name, written)
        # Eje en x = 50 y chasis de -200 a 100: la huella va de -250 a 50 mm.
        polygon = NavigationFiles.footprint(model)
        xs, ys = zip(*polygon)
        for value, expected in zip((min(xs), max(xs), max(ys)), (-0.255, 0.055, 0.13)):
            self.assertAlmostEqual(value, expected, 2)


class TestMoveIt(Base):
    def arm(self, tool=False):
        base, a, b = self.parts()
        fingers = [addBox(self.asm, n, (5, 5, 20), plc(140, y, 25)) for n, y in (("F1", 0), ("F2", 15))]
        self.doc.recompute()
        addJoint(self.group, "Revolute", base, a, plc(0, 0, 20), label="Uno")
        addJoint(self.group, "Revolute", a, b, plc(100, 0, 20), label="Dos")
        for finger in fingers:
            addJoint(self.group, "Slider", b, finger, finger.Placement, label="Mueve" + finger.Name)
        if tool:
            RobotItems.createFrame(self.asm, RobotItems.FRAME, b, plc(130, 0, 20))
        return self.build()

    def test_arm_and_gripper_groups(self):
        for tool in (False, True):
            with self.subTest(tool=tool):
                self.tearDown()
                self.setUp()
                arm, gripper = MoveItFiles.planningGroups(self.arm(tool))
                self.assertEqual([j.name for j in arm.joints], ["uno", "dos"])
                self.assertEqual((arm.base, arm.tip), ("base_link", "tool0" if tool else "armb"))
                self.assertEqual([j.name for j in gripper.joints], ["muevef1", "muevef2"])
                self.assertIs(gripper.parent, arm)

    def test_export(self):
        model = self.arm(True)
        model.computeMasses()
        with tempfile.TemporaryDirectory() as folder:
            options = ExportURDF.ExportOptions(gazebo="gz", moveit=True)
            path, written = ExportPackage.exportPackage(model, options, folder)
            srdf = ET.parse(os.path.join(path, "config", "moveit", f"{model.name}.srdf")).getroot()
            urdf = ET.parse(os.path.join(path, "urdf", f"{model.name}.urdf")).getroot()
        self.assertIn("launch/moveit.launch.py", written)
        links = {e.get("name") for e in urdf.findall("link")}
        for pair in srdf.findall("disable_collisions"):
            self.assertLessEqual({pair.get("link1"), pair.get("link2")}, links)
        self.assertIn(srdf.find("group/chain").get("tip_link"), links)

    def test_gazebo_limits_have_a_margin(self):
        """La posición de reposo no puede coincidir con el tope de la articulación simulada."""
        base, a, _ = self.parts()
        joint = addJoint(self.group, "Slider", base, a, plc(0, 0, 20), label="Pinza")
        joint.EnableLengthMin = joint.EnableLengthMax = True
        joint.LengthMin, joint.LengthMax = 0, 15
        model = self.build()
        model.computeMasses()
        for gazebo, low, high in (("none", 0, 0.015), ("gz", -0.0001, 0.0151)):
            with tempfile.TemporaryDirectory() as folder:
                options = ExportURDF.ExportOptions(gazebo=gazebo)
                path, _ = ExportPackage.exportPackage(model, options, folder)
                root = ET.parse(os.path.join(path, "urdf", f"{model.name}.urdf")).getroot()
            limit = root.find("joint[@name='pinza']/limit")
            self.assertAlmostEqual(float(limit.get("lower")), low, 9)
            self.assertAlmostEqual(float(limit.get("upper")), high, 9)
            command = {p.get("name"): float(p.text) for p in root.iterfind(".//command_interface/param")}
            if command:
                self.assertEqual(command, {"min": 0.0, "max": 0.015})

    def test_only_wheels_is_an_error(self):
        self.tearDown()
        self.doc = App.newDocument("TestRobot")
        assembly, _, _, _, joints = mobileRobot(self.doc)
        RobotItems.createDrive(assembly, joints[:1], joints[1:])
        with self.assertRaises(RobotError):
            MoveItFiles.planningGroups(RobotModel.buildRobot(assembly))


def writeFile(folder, path, text):
    full = os.path.join(folder, *path.split("/"))
    os.makedirs(os.path.dirname(full), exist_ok=True)
    with open(full, "w", encoding="utf-8") as file:
        file.write(text)
    return full


WORLD = """<?xml version="1.0"?>
<!-- gz topic -t /a --once --->
<sdf version="1.9" xmlns:gz="http://gazebosim.org/schema"><world name="nave">
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <include><uri>model://sun</uri></include>
  <include><uri>model://estante</uri><pose>1 0 0 0 0 0</pose></include>
  <include><uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Cone</uri></include>
  <model name="pared" gz:marca="1"><link name="l"><visual name="v">
    <geometry><mesh><uri>meshes/pared.obj</uri></mesh></geometry>
    <material><pbr><metal><albedo_map>file://../texturas/ladrillo.png</albedo_map></metal></pbr></material>
  </visual><collision name="c">
    <geometry><plane><normal>0 0 1</normal></plane></geometry></collision></link></model>
  <model name="viejo"><plugin filename="gz_ros2_control-system" name="x"/></model>
  <include><uri>file://<urdf-string></uri><name>otro</name></include>
  <include><uri>model://perdido</uri></include>
</world></sdf>"""


class TestWorlds(Base):
    def setUp(self):
        super().setUp()
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.folder = temporary.name
        self.library = os.path.join(self.folder, "biblioteca")
        patch = mock.patch.object(Worlds, "libraryFolder", lambda: self.library)
        patch.start()
        self.addCleanup(patch.stop)
        source = os.path.join(self.folder, "paquete")
        self.file = writeFile(source, "worlds/Nave Uno.sdf", WORLD)
        writeFile(source, "worlds/meshes/pared.obj", "mtllib pared.mtl\n")
        writeFile(source, "worlds/meshes/pared.mtl", "newmtl a\nmap_Kd color.png\n")
        writeFile(source, "worlds/meshes/color.png", "c")
        writeFile(source, "texturas/ladrillo.png", "t")
        writeFile(source, "models/estante/model.config", "<model/>")
        writeFile(
            source,
            "models/estante/model.sdf",
            '<sdf version="1.9"><model name="e"><include><uri>model://balda</uri></include>'
            "</model></sdf>",
        )
        writeFile(source, "models/balda/model.sdf", '<sdf version="1.9"><model name="b"/></sdf>')

    def names(self):
        return [w.name for w in Worlds.listWorlds()]

    def test_import_copies_what_the_world_uses(self):
        self.assertEqual(self.names(), ["rooms", "sensors"])
        world, copy = Worlds.importWorld(self.file)
        self.assertEqual(self.names(), ["rooms", "sensors", "nave_uno"])
        self.assertEqual(copy.missing, ["model://perdido"])
        self.assertEqual(len(copy.online), 1)
        self.assertEqual(len(copy.notes), 2)
        for path in (
            "nave_uno.sdf", "meshes/pared.obj", "meshes/pared.mtl", "meshes/color.png",
            "resources/ladrillo/ladrillo.png", "models/estante/model.sdf", "models/balda/model.sdf",
        ):  # fmt: skip
            self.assertTrue(os.path.isfile(os.path.join(world.folder, *path.split("/"))), path)
        with open(world.file, encoding="utf-8") as file:
            text = file.read()
        self.assertIn('gz:marca="1"', text)
        self.assertIn("<albedo_map>resources/ladrillo/ladrillo.png</albedo_map>", text)
        self.assertIn('<light type="directional" name="sun">', text)
        self.assertNotIn("viejo", text)
        # La copia tiene que valerse sola, sin mirar en el origen.
        self.assertEqual(Worlds.inspect(world).missing, ["model://perdido"])

    @unittest.skipUnless(os.name == "nt", "rutas de WSL")
    def test_wsl_paths(self):
        path = os.path.abspath(self.file).replace("\\", "/")
        self.assertEqual(
            Worlds._localPath(f"/mnt/{path[0].lower()}{path[2:]}", "C:/x.sdf"),
            os.path.abspath(self.file),
        )
        self.assertIsNone(Worlds._localPath("/home/nadie/x.dae", "C:/x.sdf"))

    def test_library_names(self):
        first, _ = Worlds.importWorld(self.file)
        second, _ = Worlds.importWorld(self.file)
        self.assertEqual((first.name, second.name), ("nave_uno", "nave_uno_2"))
        self.assertRaises(RobotError, Worlds.renameWorld, second, "nave uno")
        self.assertRaises(RobotError, Worlds.renameWorld, second, "rooms")
        self.assertRaises(RobotError, Worlds.importWorld, first.file)
        self.assertRaises(RobotError, Worlds.removeWorld, Worlds.listWorlds()[0])
        Worlds.renameWorld(second, "Almacén")
        self.assertEqual(self.names()[2:], ["almacen", "nave_uno"])
        # Copiados a mano: carpeta con nombre libre, archivo suelto y carpetas que no son mundos.
        text = Worlds.builtinText("rooms")
        writeFile(self.library, "Mi Casa/plano.world", text)
        writeFile(self.library, "Mi Casa/model.sdf", '<sdf version="1.9"><model name="m"/></sdf>')
        writeFile(self.library, "rooms.sdf", text)
        writeFile(self.library, "otros/notas.txt", "")
        self.assertEqual(self.names()[2:], ["almacen", "mi_casa", "nave_uno", "rooms_2"])
        self.assertTrue(Worlds.findWorld("mi_casa").file.endswith("plano.world"))

    def test_bad_files_are_rejected(self):
        for text in ("no es xml", "<robot/>", '<sdf version="1.9"><model name="m"/></sdf>'):
            path = writeFile(self.folder, "malo.sdf", text)
            self.assertRaises(RobotError, Worlds.importWorld, path)
        self.assertEqual([f for f in os.listdir(self.library)], [])

    def test_export_selected_worlds(self):
        Worlds.importWorld(self.file)
        base, a, _ = self.parts()
        addJoint(self.group, "Revolute", base, a, plc(0, 0, 20), label="Giro")
        model = self.build()
        model.computeMasses()

        def export(**options):
            options = ExportURDF.ExportOptions(**options)
            return ExportPackage.exportPackage(model, options, self.folder)

        names = ["nave_uno", "rooms"]
        path, written = export(gazebo="gz", worlds=names, startWorld="nave_uno")
        self.assertIn("worlds/nave_uno/models/balda/model.sdf", written)
        self.assertIn("worlds/rooms.sdf", written)
        self.assertNotIn("worlds/sensors.sdf", written)
        self.assertTrue(any("perdido" in text for _, text in model.messages))
        world = ET.parse(os.path.join(path, "worlds", "nave_uno", "nave_uno.sdf")).find("world")
        plugins = [p.get("name").split("::")[-1] for p in world.findall("plugin")]
        self.assertEqual(sorted(plugins), sorted(name for name, _, _ in Worlds._SYSTEMS))
        with open(os.path.join(path, "launch", "gazebo.launch.py"), encoding="utf-8") as file:
            launch = file.read()
        compile(launch, "gazebo.launch.py", "exec")
        self.assertIn('default_value="nave_uno"', launch)
        with open(os.path.join(path, "CMakeLists.txt"), encoding="utf-8") as file:
            self.assertIn(" worlds", file.read())
        self.assertRaises(RobotError, export, gazebo="none", worlds=names)
        self.assertRaises(RobotError, export, gazebo="gz", startWorld="rooms")
        self.assertRaises(RobotError, export, gazebo="gz", worlds=["borrado"])
