# SPDX-License-Identifier: LGPL-2.1-or-later
"""Pruebas del modelo de robot. Se ejecutan dentro de FreeCAD con tests/run_tests.py.

Las cinemáticas se comprueban moviendo el ensamblaje con el solver de Assembly y comparando la
posición de cada pieza con la que da el robot exportado para los mismos valores.
"""

import math
import os
import tempfile
import unittest
import xml.etree.ElementTree as ET

import FreeCAD as App
from helpers import V, Rot, addBox, addJoint, forward, ground, newAssembly, plc, simulate

from freecad.assemblyrobot import ExportPackage, ExportURDF, MassProperties, RobotModel
from freecad.assemblyrobot import JointRobotProperties as Settings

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
        self.assertAlmostEqual(float(shoulder.find("limit").get("upper")), math.pi / 4, 6)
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
