> I developed my portfolio website — kutluhanaktar.com — from scratch and decided to migrate all of my codebase to GitHub to provide a simple and straightforward experimentation or replication method for my proof-of-concept projects. Nonetheless, since I focused on demonstrating my thought process and experiment results thoroughly in the written tutorial format, including but not limited to PCB and 3D model designing steps, I could not provide enough information to fully explain my concepts and instructions via GitHub descriptions only. Thus, I highly recommend inspecting the associated project tutorials and videos on my portfolio website or other platforms (maker communities), i.e., Hackster, Hackaday, and Instructables.

# Original Project Publication Date

**December 24, 2026**

# Description

**Via ROS 2, adjust lift mechanism, control linear actuator, move chassis, and display custom YOLOv11 inference results on a web application.**

Initially, I developed this project to host a workshop on behalf of Arduino at the first ROSCon Türkiye to showcase Arduino VENTUNO Q's extraordinary features for building robotics projects with ROS 2. Thus, I designed the whole robot structure as a 3D-printable modular kit and selected sensors and components widely available in Türkiye in order to provide parts to the participants easily. In this regard, you might notice some odd choices, such as utilizing a TCRT5000 infrared sensor module for lift mechanism height detection. As my workshop's main subject, I focused on how developers can prototype AI-oriented robotics solutions for niche problems with VENTUNO Q, such as shopping cart retrieval in mall parking grids (autoparks). I tried to develop my retrieval robot as feature-rich as possible to cover different ROS 2 packages, but not too advanced, to make the workshop beginner-friendly.

Unfortunately, the workshop was canceled; nevertheless, I had the chance to showcase my project at the booth of Türkiye's official Arduino distributor and talk about Qualcomm's innovative tools for robotics, such as the Arduino ROS bridge library and the Edge Impulse ROS package :) ROSCon was wonderful; I met great people and enjoyed being a part of the event for two days.

After ROSCon Türkiye wrapped up, I did not want to shelve this project and decided to write a project tutorial, which might benefit people planning to utilize ROS 2 on VENTUNO Q. Due to the event deadline, I only had three weeks to work on this project. Hence, I did not have time to complete one of the features I envisioned and needed to run the generic YOLOv11 object detection model trained on the COCO 80 dataset, with which I could only demonstrate that the shopping cart retrieval robot was able to detect people. As a bonus to this tutorial, I completed all features by constructing a unique dataset of empty and full shopping carts, modeled by me, expanding the existing COCO 80 dataset, and training a custom YOLOv11 object detection model on the expanded dataset. Out of curiosity, I wanted to see whether I could manage custom YOLO model training without leaving the Qualcomm edge AI ecosystem. Thus, I decided to label my shopping cart image samples on Edge Impulse, format the exported samples for YOLO, and train the YOLOv11 model on the Dragonwing IQ-9075 Evaluation Kit (EVK). Even though training took a lot longer without a GPU on the IQ-9075 EVK, I managed to train my custom YOLO object detection model and run it successfully on the VENTUNO Q.

With the addition of the custom YOLOv11 object detection model, the final version of the shopping cart retrieval robot can:

✅ run all ROS 2 packages controlling mechanical robot actions, generating real-time SLAM navigation map (2D), and running YOLOv11 model inferences,

✅ host a web application through the Arduino App Lab, letting the user display the real-time navigation map and the camera feed with YOLO inference results, adjust lift mechanism and linear actuator positions, and control the robot chassis movements,

✅ manage data transfer between the ROS 2 backend processes - running on the Dragonwing IQ8 (QCS8275) microprocessor (MPU) - and the web application via the ROS bridge suite server (WebSocket),

✅ manage data transfer between the ROS 2 backend processes and the Arduino sketch - running on the STM32H5F5 microcontroller (MCU) - via the Arduino RouterBridge ROS library.


# Inspect the project tutorial on:

- **[kutluhanaktar.com](https://www.kutluhanaktar.com/projects/AI_driven_Shopping_Cart_Retrieval_Robot_VENTUNO_Q_ROS_2/)**
- **[Hackster.io](https://www.hackster.io/kutluhan-aktar/ai-driven-shopping-cart-retrieval-robot-ventuno-q-ros-2-18cdb6)**
- **[Instructables](https://www.instructables.com/AI-driven-Shopping-Cart-Retrieval-Robot-VENTUNO-Q-/)**
- **[Hackaday](https://hackaday.io/project/207929-ai-driven-shopping-cart-retrieval-robot-ros-2)**

<img width="1024" height="768" alt="roscon_türkiye_2" src="https://github.com/user-attachments/assets/2e10ea89-f3b1-4fa6-bc74-a7155d38526a" />

<img width="1024" height="768" alt="run_6_custom_model" src="https://github.com/user-attachments/assets/f55e0c35-e096-41cb-8c37-459da3fd5d40" />

<img width="1024" height="768" alt="run_8_custom_model" src="https://github.com/user-attachments/assets/78ce1ad5-b616-4c58-a701-060ccfcef376" />

<img width="1024" height="556" alt="web_app_run_6_actuator" src="https://github.com/user-attachments/assets/43f4798f-60e3-45fe-8d38-5cd28adf2776" />

<img width="1024" height="768" alt="run_9_custom_model" src="https://github.com/user-attachments/assets/a3560b92-c24c-4a56-b60c-30eae9e6323e" />

<img width="1024" height="768" alt="run_15" src="https://github.com/user-attachments/assets/9aaf021d-d86b-47d9-9ed1-87c5476528c5" />
