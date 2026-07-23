## 🛸 Platform Setup - Example Workflow

This example uses a quadrotor biplane designed at the Advanced Control Systems Lab (ACSL), Virginia Tech.

> [!NOTE]
> If you have not already installed the SolidWorks Plugin, please refer to [SolidWorks Plugin](Solid-Plugin) for installation instructions, as the steps below assume it is already installed.

> [!TIP]
> Exported models can be imported into Chrono for simulation. However, color information from SolidWorks is not preserved in the `.obj` files. To restore colors, follow the [Blender post-processing instructions]().

### 1. Export Assembly as Single Part (Excluding Propellers)

- **Remove the propellers** from the final assembly file you have created for the UAV.
- **Export the assembly file** for the entire model as a single part (without propellers).

### 2. Simplify the Exported Part

- **Open the exported part file.**
- **Delete all complex geometric bodies** as shown in the figures below.

> [!NOTE]
> We are simplifying the model visually by deleting the **bodies**. This does not affect the assembly’s mass distribution or inertia properties. The Chrono SolidWorks plugin often struggles with complex curves and small parts, and it may fail to export a usable `.obj` file.
  
<p align="center">
  <img src="images/solidworks-screenshots/step1/solidworks-remove-bodies-1.png" alt="Remove complex parts like the electronics">
</p>
<p align="center"><em>Remove complex parts like the electronics</em></p>

<p align="center">
  <img src="images/solidworks-screenshots/step1/solidworks-remove-bodies-3.png" alt="Remove complex parts like the flight computer">
</p>
<p align="center"><em>Remove complex parts like the flight computer</em></p>

<p align="center">
  <img src="images/solidworks-screenshots/step1/solidworks-remove-bodies-2.png" alt="Remove the internals of the motors">
</p>
<p align="center"><em>Remove the internals of the motors</em></p>

<p align="center">
  <img src="images/solidworks-screenshots/step1/solidworks-before-removal.png" alt="Internals of the motors before the removal of internal bodies">
</p>
<p align="center"><em>Internals of the motors before the removal of internal bodies</em></p>

<p align="center">
  <img src="images/solidworks-screenshots/step1/solidworks-after-removal.png" alt="Internals of the motors after the removal of internal bodies">
</p>
<p align="center"><em>Internals of the motors after the removal of internal bodies</em></p>

<p align="center">
  <img src="images/solidworks-screenshots/step1/solidworks-trim-screws.png" alt="Trim the screw threads on the motors by an extrusion cut">
</p>
<p align="center"><em>Trim the screw threads on the motors by an extrusion cut</em></p>

### 3. Combine and Save the Simplified Part

- **Combine the remaining bodies into a single body.**
- **Save the part file.**

<p align="center">
  <img src="images/solidworks-screenshots/step1/solidworks-convert-to-one-body.png" alt="Combine the bodies to a single body part">
</p>
<p align="center"><em>Combine the bodies to a single body part</em></p>

<p align="center">
  <img src="images/solidworks-screenshots/step1/solidworks-after-convert-to-one-body.png" alt="How it looks after the bodies are combined">
</p>
<p align="center"><em>How it looks after the bodies are combined</em></p>


### 4. Create Primitive Collision Shapes

- **Open the combined and simplified UAV body part** (without propellers).
- **Create primitive collision shapes** as needed.

<p align="center">
  <img src="images/solidworks-screenshots/step2/solidworks-collision-shape-after.png" alt="Create sketches about the potentional collision zones">
</p>
<p align="center"><em>Create sketches about the potentional collision zones</em></p>

<p align="center">
  <img src="images/solidworks-screenshots/step2/solidworks-collision-shape-creation.png" alt="Unpick the merge bodies option during extrusion">
</p>
<p align="center"><em>Unpick the merge bodies option during extrusion</em></p>

<p align="center">
  <img src="images/solidworks-screenshots/step2/solidworks-collision-final-shapes.png" alt="How collision shapes look in the tree">
</p>
<p align="center"><em>How collision shapes look in the tree</em></p>

### 5. Save and Exit

- **Save your changes.**
- **Exit the part file.**

### 6. Create a New Assembly for the creation of the Chrono assets

- **Open a new assembly file.**
- **Import the propellers** according to their real-life positions.

### 7. Mate Propellers to Drone Body

- **Use concentric and coincident mates** to attach the propellers to the drone body.

<p align="center">
  <img src="images/solidworks-screenshots/step3/solidworks-mate-propellers.png" alt="Mate the propellers to the motor using concentric and coincident mates">
</p>
<p align="center"><em>Mate the propellers to the motor using concentric and coincident mates</em></p>


### 8. Sketch Motor Centers

- **After mating, open a sketch on the plane of the motors.**
- **Add points to represent the centers of each motor.**

### 9. Create Reference Frames for Motors

- **Create reference frames for the motors** using:  
  `Insert > New Reference Frame > Axis`
- **Select each motor center point and place the axes.**

<p align="center">
  <img src="images/solidworks-screenshots/step3/solidworks-create-motor-frames.png" alt="Create motor frames">
</p>
<p align="center"><em>Create motor frames</em></p>

### 10. Set Drone Body as "Float"

- **Set the drone body part as "float"** (not fixed) in the assembly.

### 11. Prepare for chrono::SolidWorks Plugin

- **You are now ready to use the chrono::SolidWorks plugin.**
- **First, set the collision shapes.**

### 12. Assign Collision Shapes

- **Expand the drone part in the tree.**
- **Select the bodies that correspond to the collision shape extrusions** created in step 4.
- **Set them as primitive collision shapes.**

### 13. Export Model and Generate Code

- **Export the model.**
- **Generate code (choose C++ or Python) for Project Chrono** based on your preferred language.

### 14. Done

- **You have completed the workflow.**

<p align="center">
  <img src="images/solidworks-screenshots/step4/solidworks-final-output-with-collision-shapes.png" alt="Final output of solidworks assembly after exporting to code.">
</p>
<p align="center"><em>Final output of solidworks assembly after exporting to code</em></p>

---

## 📝 License

The Chrono Project SolidWorks plug-in is licensed under the BSD 3-Clause License. See the [![BSD License](https://img.shields.io/badge/License-BSD%203--Clause-blue.svg)](https://github.com/projectchrono/chrono-solidworks/blob/master/LICENSE) for details.

---