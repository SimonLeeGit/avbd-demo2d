# Quick Start Guide: AVBD Cloth Simulation

## 🚀 5-Minute Quick Start

### Step 1: Build the Project

```bash
# Clone the repository
git clone --recurse-submodules https://github.com/savant117/avbd-demo2d
cd avbd-demo2d

# Build (Native)
mkdir build && cd build
cmake ..
cmake --build . --config Release

# Run
./Release/avbd_demo2d  # or avbd_demo2d.exe on Windows
```

### Step 2: Load the Cloth Scene

1. Launch the application
2. In the UI panel, find the **"Scene"** dropdown
3. Select **"Cloth (AVBD)"** from the list
4. Watch the cloth drop and interact with obstacles!

### Step 3: Interact with the Cloth

- **Drag cloth**: Left-click and drag any particle
- **Add obstacles**: Right-click to create boxes
- **Move camera**: WASD keys or middle mouse button
- **Zoom**: Q/E keys or mouse wheel
- **Pause**: Check the "Pause" checkbox

---

## 🎮 Interactive Experiments

### Experiment 1: Test Cloth Strength

1. Load the cloth scene
2. Create several large boxes (right-click, increase "Box Size" to 5×5)
3. Drop them onto the cloth
4. Observe how AVBD maintains cloth integrity with zero stretching!

### Experiment 2: Adjust Stiffness

1. Open `source/scenes.h`
2. Find the `sceneCloth()` function
3. Modify the stiffness values:

```cpp
// Make cloth softer (like silk)
const float bendStiffness = 1000.0f;   // Was 5000.0f
const float shearStiffness = 10000.0f; // Was 50000.0f
```

4. Rebuild and run
5. Notice the cloth is now much more flexible!

### Experiment 3: Change Cloth Size

```cpp
// Make cloth finer (more detailed)
const int W = 30;  // Was 20
const int H = 30;  // Was 20
```

**Warning**: 30×30 cloth has 900 particles and 4,871 constraints. May run slower!

### Experiment 4: Adjust Solver Parameters

In the UI, try these settings:

**For stiffer cloth**:
- Iterations: 15
- Beta: 200000
- Post Stabilize: ✅ Enabled

**For softer cloth**:
- Iterations: 10
- Beta: 50000
- Post Stabilize: ✅ Enabled

**For faster simulation (lower quality)**:
- Iterations: 5
- Beta: 100000
- Post Stabilize: ❌ Disabled

---

## 🔧 Common Modifications

### Add Wind Force

Edit `source/solver.cpp`, in the `Solver::step()` function:

```cpp
// After gravity application (around line 100)
for (Rigid* b = bodies; b; b = b->next)
{
    if (b->mass > 0)
    {
        b->velocity.y += gravity * dt;
        
        // Add wind force
        b->velocity.x += 5.0f * dt;  // Wind blowing right
    }
}
```

### Change Pinning Points

Edit `source/scenes.h`, in `sceneCloth()`:

```cpp
// Pin all top edge particles (not just corners)
bool isPinned = (y == H - 1);  // Was: (y == H - 1) && (x == 0 || x == W - 1)
```

### Add Tearing

```cpp
// In structural constraints section
new Joint(
    solver,
    particles[x][y],
    particles[x + 1][y],
    { particleSize * 0.5f, 0 },
    { -particleSize * 0.5f, 0 },
    { stretchStiffness, stretchStiffness, 0.0f },
    100.0f  // Add fracture threshold (tears at 100N force)
);
```

### Change Particle Appearance

Edit `source/rigid.cpp`, in `Rigid::draw()`:

```cpp
// Change particle color
glColor3f(0.2f, 0.6f, 0.9f);  // Blue cloth (was gray)
```

---

## 📊 Performance Tuning

### If simulation is too slow:

1. **Reduce cloth size**:
   ```cpp
   const int W = 15;  // Smaller grid
   const int H = 15;
   ```

2. **Reduce iterations**:
   ```cpp
   solver->iterations = 5;  // Faster but less accurate
   ```

3. **Remove bending constraints**:
   ```cpp
   // Comment out the bending constraints section
   ```

4. **Increase particle spacing**:
   ```cpp
   const float spacing = 0.7f;  // Larger spacing = fewer particles
   ```

### If cloth is too stretchy:

1. **Increase iterations**:
   ```cpp
   solver->iterations = 15;
   ```

2. **Enable post-stabilization**:
   ```cpp
   solver->postStabilize = true;
   ```

3. **Increase beta**:
   ```cpp
   solver->beta = 200000.0f;
   ```

### If cloth is too stiff:

1. **Reduce bending stiffness**:
   ```cpp
   const float bendStiffness = 1000.0f;
   ```

2. **Reduce shear stiffness**:
   ```cpp
   const float shearStiffness = 10000.0f;
   ```

---

## 🎨 Visual Customization

### Rainbow Cloth

Edit `source/rigid.cpp`:

```cpp
void Rigid::draw()
{
    // Color based on position
    float hue = (position.x + 10.0f) / 20.0f;  // 0 to 1
    glColor3f(hue, 1.0f - hue, 0.5f);
    
    // ... rest of drawing code
}
```

### Show Constraint Forces

Edit `source/joint.cpp`:

```cpp
void Joint::draw() const
{
    float2 v0 = bodyA ? transform(bodyA->position, rA) : rA;
    float2 v1 = transform(bodyB->position, rB);

    // Color based on constraint force
    float force = length(float2{lambda[0], lambda[1]});
    float intensity = min(force / 100.0f, 1.0f);
    glColor3f(intensity, 0.0f, 1.0f - intensity);
    
    glBegin(GL_LINES);
    glVertex2f(v0.x, v0.y);
    glVertex2f(v1.x, v1.y);
    glEnd();
}
```

---

## 🐛 Troubleshooting

### Problem: Cloth explodes on startup

**Solution**: Reduce time step or beta parameter
```cpp
solver->dt = 1.0f / 120.0f;  // Smaller time step
solver->beta = 50000.0f;     // Slower penalty growth
```

### Problem: Cloth falls through ground

**Solution**: Increase collision margin
```cpp
// In solver.h
#define COLLISION_MARGIN 0.001f  // Was 0.0005f
```

### Problem: Cloth is jittery

**Solution**: Enable post-stabilization and increase iterations
```cpp
solver->postStabilize = true;
solver->iterations = 15;
```

### Problem: Particles overlap

**Solution**: Increase particle size or spacing
```cpp
const float particleSize = 0.4f;  // Larger particles
const float spacing = 0.6f;       // More spacing
```

---

## 📚 Next Steps

### Learn More

- Read [CLOTH_SIMULATION.md](CLOTH_SIMULATION.md) for detailed implementation
- Read [COMPARISON.md](COMPARISON.md) for AVBD vs XPBD vs FEM comparison
- Visit the [AVBD project page](https://graphics.cs.utah.edu/research/projects/avbd/)

### Advanced Topics

1. **Self-Collision**: Implement spatial hashing for cloth self-collision
2. **Cutting**: Add interactive cloth cutting with mouse
3. **Sewing**: Connect multiple cloth pieces with constraints
4. **Aerodynamics**: Add realistic wind forces based on cloth orientation
5. **GPU Acceleration**: Port the solver to CUDA or OpenCL

### Contribute

Found a bug or have an improvement? Contributions are welcome!

---

## 🎉 Have Fun!

Experiment with different parameters, create interesting scenes, and explore the power of AVBD for cloth simulation!

**Pro Tip**: Try creating a "cloth curtain" by pinning only the top edge, or a "tablecloth" by starting the cloth horizontally!

---

## 📝 Code Snippet: Custom Cloth Scene

Here's a template for creating your own cloth scene:

```cpp
static void sceneMyCloth(Solver* solver)
{
    solver->clear();
    
    // Ground
    new Rigid(solver, { 100, 1 }, 0.0f, 0.5f, { 0, -5, 0 });
    
    // Cloth parameters
    const int W = 20, H = 20;
    const float size = 0.3f, spacing = 0.5f;
    const float startX = -W * spacing * 0.5f;
    const float startY = 10.0f;
    
    // Create particles
    Rigid* particles[W][H];
    for (int x = 0; x < W; x++)
        for (int y = 0; y < H; y++)
        {
            bool pinned = /* your pinning logic */;
            particles[x][y] = new Rigid(
                solver, {size, size}, pinned ? 0.0f : 0.1f, 0.5f,
                {startX + x * spacing, startY - y * spacing, 0}
            );
        }
    
    // Add constraints (stretch, shear, bending)
    // ... your constraint code here ...
    
    // Add obstacles
    // ... your obstacle code here ...
}
```

Add it to the `scenes[]` array and `sceneNames[]` array in `scenes.h`, and you're done!

---

**Happy Coding! 🚀**
