# Introduction

Collision detection is an essential feature of any real-time rendering system and game engine. It allows objects to interact physically and prevents them from passing through each other. Modern engines typically combine narrow phase algorithms, which compute precise intersections between shapes, with broad phase spatial partitioning structures that reduce the number of required checks (Ericson, 2005). The Separating Axis Theorem (SAT) is one of the most popular narrow phase methods for oriented bounding boxes (OBBs). It provides a mathematically robust way to determine whether two convex shapes intersect by projecting them onto a set of candidate axes (Skeffles, 2022). SAT is particularly useful in 3D engines because it handles rotated objects efficiently and produces reliable results even under continuous motion.

However, SAT becomes extremely expensive when applied to large numbers of objects, since the naive implementation requires O(n²) checks. In order to deal with this, most engines use a hierarchical spatial partitioning structure, where the world is partitioned into smaller regions/chunks. Using Octree and inserting objects into it, the engine can check for collisions with only the objects within the same node or its neighbors. This significantly reduces unnecessary comparisons. This broad phase acceleration is essential for maintaining real-time performance as scene complexity increases, especially in simulations with hundreds or thousands of dynamic objects.

For this project, I implement OBB collision detection using the traditional SAT approach, described by Ericson (2005), combined with both strict and loose Octree variants to evaluate their performance characteristics. The goal is to measure how Octree depth, node size, and looseness influence the number of collision checks and overall frame time. These experiments reflect common engine development concerns, where balancing accuracy and performance is crucial for scalable real-time systems.

# Research and Implementation

Since I was going to start implementing the collision detection system, I wanted to first get to know the basics of how collision detection works and what methods are used in most real-time engines. The starting idea was to have a basic Axis-Aligned Bounding-Box (AABB) collision system with the help of SAT. When I met with my professor, however, we discussed this, and I was told not to bother with the AABB stage at all. However, an AABB, being less general and less applicable to the purposes of the project, seemed to be a more complicated problem to deal with than Oriented Bounding-Box (OBB) collision detection, and so would be simpler to avoid altogether.

For this, I developed a class CubeCollider which holds all the data that is needed for an oriented bounding box: Position, the 3 local axes, and scale. This class also introduces a method that establishes SAT theory in code and prints both OBBs on the 15 candidate axes, and determines whether a separating axis exists or not. If there is no axis of separation, then the two colliders overlap.

I wanted to test that the implementation of the SAT is correct, so I added it to a naive collision detection loop in main.cpp. This loop runs through all of the colliders in the scene and performs an O(n²) baseline. While this is a very inefficient method, it is important for creating a baseline; all future optimizations, including the Octree, are compared to this naive approach to gauge performance gains.

<img width="654" height="280" alt="Naive Collision Checks" src="https://github.com/user-attachments/assets/bca4c80f-a993-41ae-a50b-890ef9aa2a02" />

After this was done, I created an Octree data structure, splitting the world into spatial regions, so that after doing that, I can do fewer checks and remove pairs that can't intersect just because they are too far away. The first thing was the creation of this Octree structure, and each node correctly representing a region of space that had been subdivided. I reused my own CubeCollider rendering system, and I made it so each Octree node can be rendered like a wireframe cube, making debugging simpler. This allowed me to verify that the object was placed in the right nodes and the tree was split as anticipated. Now that there's an Octree, the naive O(n²) loop could be turned into a “broad phase pass”, where we would only have to check the colliders in the same node or adjacent nodes, drastically cutting the number of SAT checks per frame.

<img width="433" height="432" alt="Octree" src="https://github.com/user-attachments/assets/08dfdb9c-1bdb-4f19-970f-064786e71fd4" />

In order to continue, I had to come up with a method for populating the Octree. For this, I followed Ericson’s straddling‑based insertion approach. The principle behind it is simple: if the object is not contained completely in a child node (it overlaps with one or more of the node's separating planes), it is stored at the current node. If it does fit in cleanly, the insertion continues recursively until it is inserted into the appropriate child. The octant index is calculated by considering the placement of the center of the object on each axis (left or right on X-axis, below or above on Y-axis, behind or in front on Z-axis) relative to the center of the node. The three comparisons create a 3-bit index (0 to 7) which selects the right child node. This technique guarantees that objects will be put as deep as possible in the tree without breaking the rule of spatial correctness and without forcing objects into nodes that do not belong.

How insertion works:

<img width="455" height="315" alt="Octree Insert" src="https://github.com/user-attachments/assets/dfb03fe2-77db-4417-824c-48e31ee72c2b" />

This approach was not suitable for OBBs, however, since the extent of an OBB along an axis is influenced not only by the size of the OBB, but also by its orientation. The correct way to do this is to calculate the OBB’s orthographic radius on each node axis of the octree. I could use the OBB's half‑sizes and the dot products of the OBB's orientation matrix against the X, Y, and Z planes to accurately determine if the OBB overlaps a plane of division. This radius will provide proper straddling for rotated boxes and will only place an object in children nodes when it is a complete fit in one octant. The only downside of this method is that it requires a few additional dot-product calculations, but the accuracy gained is essential for handling rotated objects correctly.

<img width="446" height="447" alt="Octree Insert" src="https://github.com/user-attachments/assets/0277eb2f-8bcd-4f51-9d67-99694e45f0a6" />

Once the Octree is populated, the next step is to efficiently detect collisions between the colliders stored in its nodes. The collision‑checking function performs this in three stages: intra-node checks, parent-child checks, and sibling checks, followed by a recursive descent into the child nodes. This ensures that all potentially intersecting pairs are tested exactly once, without falling back to the naive O(n²) approach.

Intra‑node collision checks:

<img width="412" height="224" alt="Intra‑Node Collision Checks" src="https://github.com/user-attachments/assets/a514a42d-3080-4063-ab21-e6ce6e5130d9" />

Parent-Child collision checks:

<img width="341" height="281" alt="Parent-Child Collision Checks" src="https://github.com/user-attachments/assets/a39eb6ef-268e-4433-8d28-3e9ef545b28c" />

Sibling collision checks:

<img width="377" height="377" alt="Sibling Collision Checks" src="https://github.com/user-attachments/assets/0273e311-6d5f-47bf-a1a4-6dc9374426ef" />

Finally, the function recursively processes each child node. This ensures that the entire tree is traversed and that collision checks are performed at every level.

With this done, I had met my initial goal, but I wasn't satisfied with the performance. This made me consider whether there was any further optimisation possible for this structure. A natural next step was a loose octree, where the range was not necessarily a cube, but was still represented as an octree, but one with additional data stored. The strict octree already gave all the required data and structure, while the additional data was relatively easy to add in: just a looseness factor, which in most of the cases extends the reach of a node by x2. This expansion enables other objects that otherwise would require more than one child to be easily contained within the sole child. In consequence, a lot less is stored at higher levels of the tree and many fewer straddling cases.

This structural change can directly affect the performance. A strict octree contains lots of OBBs that overlap node boundaries, particularly OBBs that are rotated, which cannot be deeply inserted into the tree. They are stored in parent nodes, which leads to more levels of collision checking at higher levels. The other extreme is the loose octree, which avoids these overlaps of boundaries and can have most of its child nodes expanded, thus placing most objects far down the tree. With these larger nodes, objects now descend deeper into the tree, giving the partitioning more discriminatory power (Ericson, 2005). This results in smaller collider lists per node, fewer parent/child checks, and fewer checks between siblings, and ultimately in an efficient overall broad-phase. The advantage of the loose octree is that it often requires a large memory increase because the volume of the nodes is increased, but on the other hand, the number of collision checks can be significantly reduced, particularly when there are many dynamic and/or rotated objects in the scene.

# Benchmarking

The benchmarking tool is used to evaluate the performance of the collision detection system with various configurations. It has the ability to compare the naive SAT approach, the strict Octree, and the loose Octree in a consistent and repeatable manner, as it stores the results of performance measurements obtained over a fixed number of frames. The tool is separate from simulation logic and will only watch the engine while there are no interactions between the measurement and the results.
The program initializes a benchmark run with a number of frames the tool should record and a label for the mode (Naive, Strict Octree, Loose Octree). Once turned on, it goes into a recording mode, accumulating data each frame. It keeps the FPS, the millisecond time taken to each frame, and the number of collisions performed by the collision system that is active. Values are added onto internal history buffers until the desired number of frames has been reached.
When the recording finishes, an auto-generated CSV file is created. The file is structured as a table of one row per frame and followed by a metadata header with the collision mode and number of cubes. The FPS, frame time, and number of collision checks are shown in each row. The results stay fit in this compact format, which helps it to be loaded into spreadsheets or plotting tools to visually compare results.
The benchmarking tool emphasizes the simplicity of the system - only the essential timing and collision check data are recorded, and then exported in a clean format - in order to create a solid baseline assessing the performance characteristics of all the implemented collision detection strategies during the project.

<img width="608" height="282" alt="Updating every frame" src="https://github.com/user-attachments/assets/e6d843c8-81e2-4588-bb36-219f9ef867c2" />

<img width="523" height="202" alt="Data Overview" src="https://github.com/user-attachments/assets/a4472e3a-e37b-4b5a-aa12-3ddf23cdcaa1" />

# Test and Analysis

