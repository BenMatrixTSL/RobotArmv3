/**
 * Robot Arm 3D Visualization
 * 
 * This module creates a 3D visualization of the robot arm using Three.js.
 * It displays the arm based on kinematics parameters and updates in real-time
 * as joint angles change.
 * 
 * Simple, beginner-friendly 3D rendering.
 */

class RobotArm3D {
    constructor(containerId) {
        this.container = document.getElementById(containerId);
        this.scene = null;
        this.camera = null;
        this.renderer = null;
        // 'perspective' or 'orthographic' - see setCameraProjection()
        this.cameraMode = 'perspective';
        // Orthographic camera's half-height (world units), kept so
        // onWindowResize() can recompute left/right on an aspect change
        // without altering how "zoomed in" the view looks
        this.orthoHalfHeight = 200;
        // Point in space the camera looks at (used for rotate and pan)
        this.cameraTarget = new THREE.Vector3(0, 0, 0);
        this.robotArm = null;
        this.urdfRobot = null;       // Robot loaded via URDFLoader
        this.urdfJointNames = [      // Mapping from joint index to URDF joint name (6 DOF)
            'joint1_base_yaw',
            'joint2_shoulder_pitch',
            'joint3_elbow_pitch',
            'joint4_wrist_roll',
            'joint5_wrist_pitch',
            'joint6_wrist_roll_2'
        ];
        this.toolMountGroup = null;  // Overlay: flange mount + tool tip (coordinate 7)
        this.jointAngles = [];
        this.targetAngles = []; // Target angles for animation
        this.animating = false;
        this.jointConfigs = [];
        this.animationId = null;
        this.controls = null; // Camera controls
        this.animationSpeed = 0.1; // Speed of animation (0.1 = 10% per frame, adjust for faster/slower)
        this.isAnimating = false; // Track if animation is in progress
        this.hasLoggedSizeWarning = false; // Track if we've already logged the size warning
        this.deadZoneGroup = null; // Group for dead zone boxes
        this.storedPositionsGroup = null; // Group for stored position markers
        this.movementTraceEndEffectorGroup = null; // Group for end effector movement trace
        this.movementTraceJointsGroup = null;      // Group for joint movement traces
        this.lastWorkspaceMaxReachMm = null; // Last radius the workspace envelope was built for

        this._initRetries = 0; // Retry counter for init()

        // Initialize Three.js
        this.init();
    }

    // Height of the drawn base cylinder (mm). Every joint is lifted by this
    // so the arm sits on top of the base rather than inside it; anything else
    // drawn from raw kinematics output must be lifted by the same amount (see
    // urdfMmToThreePos) or it lands this far below the joints it belongs to.
    static BASE_TOP_Y_MM = 20;

    // Vertical field of view (degrees) used by the perspective camera, and
    // to size the orthographic camera's frustum when switching between the
    // two so the framing stays roughly the same at the moment of the switch.
    static CAMERA_FOV_DEG = 75;

    // Radius (mm) of every joint sphere drawn in updateArmGeometry(), also
    // used for the tool mount/tip spheres in updateToolMountVisual() so the
    // whole chain looks like one consistent style rather than two different
    // ones stitched together.
    static JOINT_SPHERE_RADIUS = 15;

    /**
     * Initializes the Three.js scene, camera, and renderer
     */
    init() {
        if (!this.container) {
            console.error('Container element not found');
            return;
        }

        // Check container size
        const width = this.container.clientWidth;
        const height = this.container.clientHeight;

        if (width === 0 || height === 0) {
            this._initRetries = (this._initRetries || 0) + 1;
            if (this._initRetries > 60) {
                // Give up after ~6 s - container never became visible
                console.warn('3D visualization: container never became visible, giving up');
                return;
            }
            setTimeout(() => this.init(), 100);
            return;
        }
        this._initRetries = 0;
        
        // Reset warning flag once container is visible
        this.hasLoggedSizeWarning = false;

        console.log(`Initializing 3D visualization with container size: ${width}x${height}`);

        // Create scene
        this.scene = new THREE.Scene();
        this.scene.background = new THREE.Color(0x222222);

        // Create camera
        // Parameters: field of view, aspect ratio, near clipping plane, far clipping plane
        // Increased far plane from 1000 to 5000 to allow viewing from further away
        this.camera = new THREE.PerspectiveCamera(RobotArm3D.CAMERA_FOV_DEG, width / height, 0.1, 5000);
        this.camera.position.set(300, 300, 300);
        this.camera.lookAt(this.cameraTarget);

        // Create renderer - try with antialias first, fall back if context creation fails
        let rendererCreated = false;
        const rendererOptions = [
            { antialias: true },
            { antialias: false },
            { antialias: false, powerPreference: 'low-power' },
        ];
        for (const opts of rendererOptions) {
            try {
                this.renderer = new THREE.WebGLRenderer(opts);
                rendererCreated = true;
                break;
            } catch (e) {
                console.warn('WebGL renderer failed with options', JSON.stringify(opts), ' - ', e.message);
            }
        }
        if (!rendererCreated) {
            throw new Error('WebGL is not available in this browser. Check that hardware acceleration is enabled in browser settings.');
        }
        this.renderer.setSize(width, height);
        this.renderer.setPixelRatio(window.devicePixelRatio);
        this.container.appendChild(this.renderer.domElement);

        // A GPU process crash takes the context away. Three.js asks the
        // browser to restore it; if that never comes (Chromium blocks new
        // contexts after a crash) the page-level recovery reloads the kiosk.
        this.renderer.domElement.addEventListener('webglcontextlost', (event) => {
            console.warn('3D view: WebGL context lost');
            this.contextLostAt = Date.now();
            clearTimeout(this.contextRestoreTimer);
            this.contextRestoreTimer = setTimeout(() => {
                if (this.contextLostAt && typeof recoverFromLostWebGL === 'function') {
                    recoverFromLostWebGL('WebGL context was lost and not restored.');
                }
            }, 8000);
        });
        this.renderer.domElement.addEventListener('webglcontextrestored', () => {
            console.info('3D view: WebGL context restored');
            this.contextLostAt = null;
            clearTimeout(this.contextRestoreTimer);
        });

        // Add lights
        const ambientLight = new THREE.AmbientLight(0x404040, 0.6);
        this.scene.add(ambientLight);

        const directionalLight = new THREE.DirectionalLight(0xffffff, 0.8);
        directionalLight.position.set(200, 200, 200);
        this.scene.add(directionalLight);

        // Add grid helper
        const gridHelper = new THREE.GridHelper(500, 20, 0x444444, 0x222222);
        this.scene.add(gridHelper);

        // Add a simple table top at Z = 0 (URDF),
        // which corresponds to Y = 0 in this Three.js scene.
        const tableGeometry = new THREE.BoxGeometry(600, 10, 600);
        const tableMaterial = new THREE.MeshStandardMaterial({ color: 0x555555 });
        const tableMesh = new THREE.Mesh(tableGeometry, tableMaterial);
        // Place the table so its top surface sits at Y = 0
        tableMesh.position.y = -5;
        this.scene.add(tableMesh);

        // World axes in the ROBOT (URDF) frame, labelled. A plain AxesHelper
        // drew Three.js's own axes, so its red "X" was really the robot's Y.
        this.createWorldAxes();

        // Groups for overlays
        this.deadZoneGroup = new THREE.Group();
        this.scene.add(this.deadZoneGroup);

        this.storedPositionsGroup = new THREE.Group();
        this.scene.add(this.storedPositionsGroup);

        // Groups for movement traces
        this.movementTraceEndEffectorGroup = new THREE.Group();
        this.movementTraceEndEffectorGroup.visible = false;
        this.scene.add(this.movementTraceEndEffectorGroup);

        this.movementTraceJointsGroup = new THREE.Group();
        this.movementTraceJointsGroup.visible = false;
        this.scene.add(this.movementTraceJointsGroup);

        // Group for workspace / envelope visuals
        this.workspaceGroup = new THREE.Group();
        this.workspaceGroup.visible = true;
        this.scene.add(this.workspaceGroup);

        // Tool mount + tool tip markers (coordinate 7 from URDF fixed joint)
        this.toolMountGroup = new THREE.Group();
        this.scene.add(this.toolMountGroup);

        // Add simple orbit controls (mouse drag to rotate)
        this.setupControls();

        // Create robot arm
        this.createRobotArm();

        // Load URDF robot model. Retry for up to 5s in case the script is still loading.
        this._loadURDFWithRetry(0);

        // Handle window resize
        window.addEventListener('resize', () => this.onWindowResize());

        // Start animation loop
        this.animate();
    }

    _loadURDFWithRetry(attempt) {
        const MAX_ATTEMPTS = 10, RETRY_MS = 500;
        if (typeof URDFLoader !== 'undefined') {
            try {
                const loader = new URDFLoader();
                loader.load('kinematics.urdf', (robot) => {
                    console.log('URDF robot loaded for 3D visualization');
                    this.urdfRobot = robot;
                    this.scene.add(robot);
                    // NOTE: this bundled URDFLoader never implements setJointValue()
                    // on the parsed robot, and kinematics.urdf has no <visual> tags
                    // to render anyway - so the URDF-driven path in update() (which
                    // checks this.urdfRobot.setJointValue) never actually runs.
                    // updateArmGeometry()'s manual fallback is the only thing that
                    // ever draws the arm; hiding this.robotArm here left the whole
                    // arm invisible with only free-floating markers (tool mount,
                    // stored positions) visible. Leave it shown.
                });
            } catch (error) {
                console.error('Failed to load URDF robot:', error);
            }
        } else if (attempt < MAX_ATTEMPTS) {
            setTimeout(() => this._loadURDFWithRetry(attempt + 1), RETRY_MS);
        } else {
            console.warn('URDFLoader not available after retries - using placeholder arm.');
        }
    }

    /**
     * Sets up simple mouse controls for camera rotation and panning
     */
    setupControls() {
        let isDragging = false;
        let previousMousePosition = { x: 0, y: 0 };
        let currentAction = null; // 'rotate' or 'pan'
        
        const onMouseDown = (event) => {
            isDragging = true;
            // Left button (0) = pan, others (1, 2) = rotate
            if (event.button === 0) {
                currentAction = 'pan';
            } else {
                currentAction = 'rotate';
            }
        };
        
        const onMouseUp = () => {
            isDragging = false;
            currentAction = null;
        };
        
        const onMouseMove = (event) => {
            if (!isDragging || !currentAction) return;
            
            const deltaX = event.clientX - previousMousePosition.x;
            const deltaY = event.clientY - previousMousePosition.y;
            
            if (currentAction === 'rotate') {
                // Rotate camera around the cameraTarget
                const spherical = new THREE.Spherical();
                const offset = this.camera.position.clone().sub(this.cameraTarget);
                spherical.setFromVector3(offset);
                
                // Adjust angles based on mouse movement
                spherical.theta -= deltaX * 0.01; // Horizontal rotation
                spherical.phi += deltaY * 0.01;    // Vertical rotation
                
                // Clamp phi to prevent flipping
                spherical.phi = Math.max(0.1, Math.min(Math.PI - 0.1, spherical.phi));
                
                // Update camera position relative to target
                const newOffset = new THREE.Vector3();
                newOffset.setFromSpherical(spherical);
                this.camera.position.copy(this.cameraTarget.clone().add(newOffset));
                this.camera.lookAt(this.cameraTarget);
            } else if (currentAction === 'pan') {
                // Pan: move camera and target together, so the scene appears to slide
                const panSpeed = 0.5; // Adjust this to make panning faster/slower

                // Get camera basis vectors
                const forward = new THREE.Vector3();
                this.camera.getWorldDirection(forward);
                const right = new THREE.Vector3().crossVectors(forward, this.camera.up).normalize();
                const up = this.camera.up.clone().normalize();

                const panRight = right.multiplyScalar(-deltaX * panSpeed);
                const panUp = up.multiplyScalar(deltaY * panSpeed);

                const panOffset = new THREE.Vector3().addVectors(panRight, panUp);

                this.camera.position.add(panOffset);
                this.cameraTarget.add(panOffset);

                this.camera.lookAt(this.cameraTarget);
            }
            
            previousMousePosition = { x: event.clientX, y: event.clientY };
        };
        
        const onMouseWheel = (event) => {
            if (this.camera.isOrthographicCamera) {
                // Moving the camera has no visual effect on an orthographic
                // projection (objects don't get bigger/smaller with distance
                // - that's the point of it), so "zoom" is done via the
                // camera's own zoom factor instead.
                const zoomFactor = Math.exp(-event.deltaY * 0.001);
                this.camera.zoom = Math.max(0.1, Math.min(20, this.camera.zoom * zoomFactor));
                this.camera.updateProjectionMatrix();
            } else {
                // Zoom in/out
                const distance = this.camera.position.length();
                const newDistance = distance + event.deltaY * 0.1;

                // Increased max zoom distance from 2000 to 5000 to match increased far clipping plane
                if (newDistance > 50 && newDistance < 5000) {
                    this.camera.position.normalize().multiplyScalar(newDistance);
                }
            }

            event.preventDefault();
        };
        
        // Add event listeners to the renderer canvas
        this.renderer.domElement.addEventListener('mousedown', (e) => {
            previousMousePosition = { x: e.clientX, y: e.clientY };
            onMouseDown(e);
        });
        
        this.renderer.domElement.addEventListener('mouseup', onMouseUp);
        this.renderer.domElement.addEventListener('mousemove', onMouseMove);
        this.renderer.domElement.addEventListener('wheel', onMouseWheel);
        
        // Prevent context menu on right click
        this.renderer.domElement.addEventListener('contextmenu', (e) => {
            e.preventDefault();
        });
    }

    /**
     * Creates the robot arm visualization
     */
    createRobotArm() {
        // Remove existing arm if any
        if (this.robotArm) {
            this.scene.remove(this.robotArm);
        }

        // Create a group to hold all arm parts
        this.robotArm = new THREE.Group();
        this.scene.add(this.robotArm);
        
        // Show placeholder until configurations are loaded
        this.showPlaceholder();
    }

    /**
     * Shows a placeholder message/arm when no configurations are loaded
     */
    showPlaceholder() {
        if (!this.robotArm) {
            return;
        }

        // Clear existing arm
        this.clearGroup(this.robotArm);

        // Create a simple base to show something is working
        const baseGeometry = new THREE.CylinderGeometry(30, 30, 20, 32);
        const baseMaterial = new THREE.MeshStandardMaterial({ color: 0x666666 });
        const base = new THREE.Mesh(baseGeometry, baseMaterial);
        base.position.y = 10;
        this.robotArm.add(base);

        // Add a simple placeholder link
        const linkGeometry = new THREE.CylinderGeometry(8, 8, 100, 16);
        const linkMaterial = new THREE.MeshStandardMaterial({ color: 0x95a5a6, opacity: 0.5, transparent: true });
        const link = new THREE.Mesh(linkGeometry, linkMaterial);
        link.position.y = 70;
        link.rotateX(Math.PI / 2);
        this.robotArm.add(link);

        // Add a placeholder joint
        const jointGeometry = new THREE.SphereGeometry(15, 16, 16);
        const jointMaterial = new THREE.MeshStandardMaterial({ color: 0x3498db, opacity: 0.5, transparent: true });
        const joint = new THREE.Mesh(jointGeometry, jointMaterial);
        joint.position.y = 120;
        this.robotArm.add(joint);
    }

    /**
     * Draws the robot's world X / Y / Z axes from the base origin, with text
     * labels at the tips, mapped through urdfDirToThree() so they match the
     * coordinates shown in the app (X red, Y green, Z blue).
     */
    createWorldAxes() {
        const group = new THREE.Group();
        const LEN = 250;       // mm - reaches the edge of the grid
        const LIFT = 1;        // mm - sit just above the table top (avoids z-fighting)
        const origin = new THREE.Vector3(0, LIFT, 0);
        const axes = [
            { label: 'X', dir: { x: 1, y: 0, z: 0 }, colour: 0xe74c3c, css: '#e74c3c' },
            { label: 'Y', dir: { x: 0, y: 1, z: 0 }, colour: 0x2ecc71, css: '#2ecc71' },
            { label: 'Z', dir: { x: 0, y: 0, z: 1 }, colour: 0x3498db, css: '#3498db' }
        ];
        for (const a of axes) {
            const dir = this.urdfDirToThree(a.dir).normalize();
            const len = a.label === 'Z' ? 120 : LEN;
            group.add(new THREE.ArrowHelper(dir, origin, len, a.colour, 16, 8));

            // Faint line along the negative half so the axis reads as a line through the base
            const neg = origin.clone().addScaledVector(dir, -len);
            const negGeom = new THREE.BufferGeometry().setFromPoints([origin, neg]);
            group.add(new THREE.Line(negGeom, new THREE.LineBasicMaterial({ color: a.colour, transparent: true, opacity: 0.3 })));

            const sprite = this.createTextSprite(a.label, a.css);
            sprite.position.copy(origin).addScaledVector(dir, len + 22);
            group.add(sprite);
        }
        this.worldAxesGroup = group;
        this.scene.add(group);
    }

    /**
     * A camera-facing text label (canvas texture on a sprite), ~32 mm tall.
     * @param {string} text
     * @param {string} colour CSS colour
     * @returns {THREE.Sprite}
     */
    createTextSprite(text, colour) {
        const canvas = document.createElement('canvas');
        canvas.width = 128;
        canvas.height = 128;
        const ctx = canvas.getContext('2d');
        ctx.font = 'bold 96px sans-serif';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.lineWidth = 10;
        ctx.strokeStyle = 'rgba(0, 0, 0, 0.8)';
        ctx.strokeText(text, 64, 68);
        ctx.fillStyle = colour;
        ctx.fillText(text, 64, 68);
        const texture = new THREE.CanvasTexture(canvas);
        const material = new THREE.SpriteMaterial({ map: texture, depthTest: false, transparent: true });
        const sprite = new THREE.Sprite(material);
        sprite.scale.set(32, 32, 1);
        sprite.renderOrder = 10;
        return sprite;
    }

    /**
     * Converts a URDF-frame position (millimetres) to Three.js scene coordinates,
     * including the lift onto the top of the drawn base cylinder that
     * updateArmGeometry() applies to every joint - without it, anything drawn
     * from kinematics output (the tool mount / tip) sits BASE_TOP_Y_MM below the
     * joints it's supposed to connect to.
     * @param {{ x: number, y: number, z: number }} posMm
     * @returns {THREE.Vector3}
     */
    urdfMmToThreePos(posMm) {
        return new THREE.Vector3(posMm.y, posMm.z + RobotArm3D.BASE_TOP_Y_MM, posMm.x);
    }

    /**
     * Maps a URDF direction vector into this scene's axes (same mapping as
     * urdfMmToThreePos, without the base-height offset).
     * @param {{x:number,y:number,z:number}} d
     * @returns {THREE.Vector3}
     */
    // URDF (X forward, Y left, Z up) -> Three.js (X right, Y up, Z towards the
    // camera): X->Z, Y->X, Z->Y. This is a cyclic permutation (det +1), i.e. a
    // proper rotation. It used to be (-Y, Z, X), a reflection (det -1), which
    // only looked right because the URDF itself was a mirror image of the arm
    // until joints 1 and 4 were corrected; every mapping in this file must
    // stay a proper rotation or the model turns the opposite way to the arm.
    urdfDirToThree(d) {
        return new THREE.Vector3(d.y, d.z, d.x);
    }

    /**
     * Removes every child from a Three.js group, disposing each one's
     * geometry and material first. Several groups here (joint spheres/links,
     * tool mount markers, the workspace envelope, ...) get fully rebuilt on
     * every live status update - as often as 10x/second - so failing to
     * dispose leaks GPU buffer memory every single call: removing a mesh
     * from the scene graph only drops the JS-side reference, it does not
     * free the WebGL buffers/textures the renderer allocated for it.
     * @param {THREE.Group} group
     */
    clearGroup(group) {
        if (!group) return;
        while (group.children.length > 0) {
            const child = group.children[0];
            group.remove(child);
            if (child.geometry) child.geometry.dispose();
            if (child.material) {
                if (Array.isArray(child.material)) {
                    child.material.forEach((m) => m.dispose());
                } else {
                    child.material.dispose();
                }
            }
        }
    }

    /**
     * Draws the one continuous segment updateArmGeometry() deliberately
     * leaves out: joint 6 -> tool mounting flange (orange, "coordinate 7")
     * -> tool tip (red), with connecting links between each. This is the
     * single source of truth for anything past the last revolute joint -
     * updateArmGeometry() only draws the 6 revolute joints (+ base) so
     * there is exactly one line from the arm's end to the tool's tip,
     * not two overlapping ones. Uses forward kinematics so it works for
     * both URDF-loader and custom-mesh paths.
     */
    updateToolMountVisual() {
        if (!this.toolMountGroup) {
            return;
        }

        this.clearGroup(this.toolMountGroup);

        if (typeof robotKinematics === 'undefined' ||
            !robotKinematics ||
            typeof robotKinematics.isConfigured !== 'function' ||
            !robotKinematics.isConfigured()) {
            return;
        }

        if (!robotKinematics.fixedToolJoints || robotKinematics.fixedToolJoints.length === 0) {
            return;
        }

        const revCount = robotKinematics.getJointCount();
        const angles = [];
        for (let i = 0; i < revCount; i++) {
            angles.push(this.jointAngles[i] || 0);
        }

        let joint6PosMm = null;
        let flangePosMm = null;
        let toolTipPosMm = null;
        let toolRotation = null; // 4x4 FK matrix at the tool tip (rotation part used for the axes)

        try {
            const fkSteps = robotKinematics.getForwardKinematicsSteps(angles);
            const j6Step = fkSteps.steps && fkSteps.steps[revCount - 1];
            if (!j6Step || !j6Step.transform || typeof positionFromMatrix !== 'function') {
                return;
            }
            const j6PMeters = positionFromMatrix(j6Step.transform);
            joint6PosMm = { x: j6PMeters.x * 1000, y: j6PMeters.y * 1000, z: j6PMeters.z * 1000 };

            // Flange = joint 6's own transform with tool_mount's own origin
            // applied directly, rather than reading further into the shared
            // steps array (whose later entries also include whichever end
            // tool is currently active, which isn't what "the mount point"
            // means here, and shifts around as tools are swapped).
            if (typeof originToMatrix === 'function' && typeof multiplyMatrices === 'function') {
                const mountJoint = robotKinematics.fixedToolJoints[0];
                const flangeTransform = multiplyMatrices(j6Step.transform, originToMatrix(mountJoint.origin));
                const flangePMeters = positionFromMatrix(flangeTransform);
                flangePosMm = { x: flangePMeters.x * 1000, y: flangePMeters.y * 1000, z: flangePMeters.z * 1000 };
            }

            const fk = robotKinematics.forwardKinematics(angles);
            toolTipPosMm = fk.position;
            toolRotation = fk.rotation || null;
        } catch (error) {
            console.warn('updateToolMountVisual: could not compute tool pose', error);
            return;
        }

        if (!joint6PosMm || !flangePosMm || !toolTipPosMm) {
            return;
        }

        const joint6Three = this.urdfMmToThreePos(joint6PosMm);
        const flangeThree = this.urdfMmToThreePos(flangePosMm);
        const tipThree = this.urdfMmToThreePos(toolTipPosMm);

        const addLink = (fromV, toV) => {
            const direction = new THREE.Vector3().subVectors(toV, fromV);
            const length = direction.length();
            if (length <= 0.5) return;
            const geometry = new THREE.CylinderGeometry(8, 8, length, 16);
            const material = new THREE.MeshStandardMaterial({ color: 0x95a5a6 });
            const mesh = new THREE.Mesh(geometry, material);
            mesh.position.copy(fromV).add(direction.clone().multiplyScalar(0.5));
            const up = new THREE.Vector3(0, 1, 0);
            mesh.quaternion.setFromUnitVectors(up, direction.clone().normalize());
            this.toolMountGroup.add(mesh);
        };

        // Joint 6 -> tool mount: same style/thickness as the rest of the arm's
        // links (updateArmGeometry()), so this reads as one continuous chain.
        addLink(joint6Three, flangeThree);

        // Mounting flange (coordinate 7) - where the tool attaches to link 6.
        // Same radius as the joint spheres in updateArmGeometry() so the
        // whole chain (joints, mount, tip) reads as one consistent style.
        const mountGeometry = new THREE.SphereGeometry(RobotArm3D.JOINT_SPHERE_RADIUS, 16, 16);
        const mountMaterial = new THREE.MeshStandardMaterial({ color: 0xff8800 });
        const mountMesh = new THREE.Mesh(mountGeometry, mountMaterial);
        mountMesh.position.copy(flangeThree);
        this.toolMountGroup.add(mountMesh);

        // Tool mount -> tool tip (the fitted tool's own physical length)
        addLink(flangeThree, tipThree);

        // Tool tip (the working point IK/the position readout actually use) -
        // same radius as the joint spheres, for the same reason as the mount.
        const tipGeometry = new THREE.SphereGeometry(RobotArm3D.JOINT_SPHERE_RADIUS, 16, 16);
        const tipMaterial = new THREE.MeshStandardMaterial({ color: 0xe74c3c });
        const tipMesh = new THREE.Mesh(tipGeometry, tipMaterial);
        tipMesh.position.copy(tipThree);
        this.toolMountGroup.add(tipMesh);

        // Tool-frame axes at the tool tip (which is the mount face when no tool
        // is fitted). Drawn from the FK rotation so they turn with the wrist:
        // joint 6's roll spins the red X / green Y arrows around the blue Z
        // (tool) axis. A plain AxesHelper would stay world-aligned; drawing
        // lines from the mapped FK axes keeps this independent of helper
        // orientation conventions.
        if (toolRotation) {
            const AXIS_LEN = 28;
            const axisDir = (col) => this.urdfDirToThree({
                x: toolRotation[0][col], y: toolRotation[1][col], z: toolRotation[2][col]
            }).normalize().multiplyScalar(AXIS_LEN);
            const verts = [];
            const cols = [];
            const axisColours = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]; // X red, Y green, Z blue
            for (let i = 0; i < 3; i++) {
                const end = tipThree.clone().add(axisDir(i));
                verts.push(tipThree.x, tipThree.y, tipThree.z, end.x, end.y, end.z);
                cols.push(...axisColours[i], ...axisColours[i]);
            }
            const axesGeometry = new THREE.BufferGeometry();
            axesGeometry.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3));
            axesGeometry.setAttribute('color', new THREE.Float32BufferAttribute(cols, 3));
            const axesMaterial = new THREE.LineBasicMaterial({ vertexColors: true });
            this.toolMountGroup.add(new THREE.LineSegments(axesGeometry, axesMaterial));
        }
    }

    /**
     * Updates the robot arm visualization based on URDF joint configurations and angles
     * @param {Array} jointConfigs - Array of URDF joint configurations
     * @param {Array} jointAngles - Array of current joint angles in degrees (only for revolute joints)
     * @param {boolean} animate - Whether to animate the transition (default: true)
     */
    update(jointConfigs, jointAngles, animate = true) {
        if (!this.scene || !this.robotArm) {
            console.error('3D visualization not initialized. Scene or robotArm is null.');
            return;
        }

        // Store latest target angles. this.jointAngles holds the *displayed* angles,
        // which either snap to the target or ease towards it (see animate()).
        this.targetAngles = (jointAngles || []).slice(); // Copy the array

        if (animate && this.jointAngles.length === this.targetAngles.length &&
            !this.anglesAreEqual(this.jointAngles, this.targetAngles)) {
            if (jointConfigs && jointConfigs.length > 0) {
                this.jointConfigs = jointConfigs;
            }
            this.animating = true;
            return;
        }

        this.animating = false;
        this.jointAngles = this.targetAngles.slice();

        // If a URDF robot is loaded, drive its joints directly using URDFLoader
        if (this.urdfRobot && this.urdfRobot.setJointValue) {
            this.applyUrdfAngles(this.jointAngles);

            this.updateToolMountVisual();
            return;
        }

        // Update working envelope visual if kinematics is available
        if (typeof robotKinematics !== 'undefined' && robotKinematics.isConfigured() && robotKinematics.maxReachMm) {
            this.updateWorkspaceEnvelope(robotKinematics.maxReachMm);
        }

        // Fallback: if no URDF robot, use the simple custom arm geometry
        if (!jointConfigs || jointConfigs.length === 0) {
            console.warn('No joint configurations provided. Showing placeholder.');
            this.showPlaceholder();
            return;
        }
        
        this.jointConfigs = jointConfigs;
        this.updateArmGeometry();
        this.updateToolMountVisual();
    }

    /**
     * Drives the loaded URDF robot's joints to the given angles.
     * @param {Array} angles - Joint angles in degrees (revolute joints only)
     */
    applyUrdfAngles(angles) {
        const kinematicsJointsForUrdf = (typeof robotKinematics !== 'undefined' && robotKinematics.isConfigured())
            ? robotKinematics.getJointConfigs() : null;

        if (kinematicsJointsForUrdf && kinematicsJointsForUrdf.length > 0) {
            this.urdfJointNames = kinematicsJointsForUrdf.map(function (joint) {
                return joint.name;
            });
        }

        const jointCount = Math.min(this.urdfJointNames.length, angles.length);
        for (let i = 0; i < jointCount; i++) {
            const jointName = this.urdfJointNames[i];
            let angleDeg = angles[i] || 0;
            const kinJoint = kinematicsJointsForUrdf && kinematicsJointsForUrdf[i];
            const offset = (kinJoint && typeof kinJoint.zeroOffsetDegrees === 'number') ? kinJoint.zeroOffsetDegrees : 0;
            angleDeg = angleDeg + offset;
            const angleRad = (angleDeg * Math.PI) / 180;
            try {
                this.urdfRobot.setJointValue(jointName, angleRad);
            } catch (error) {
                // If a joint name is missing, just skip it
            }
        }
    }

    /**
     * Advances the eased transition of the displayed angles towards targetAngles
     * and redraws whichever arm representation is active.
     * @param {number} dtSeconds - Time since the previous frame
     */
    stepAnimation(dtSeconds) {
        const factor = 1 - Math.exp(-dtSeconds * 8);
        let done = true;
        for (let i = 0; i < this.targetAngles.length; i++) {
            const diff = this.targetAngles[i] - this.jointAngles[i];
            if (Math.abs(diff) < 0.05) {
                this.jointAngles[i] = this.targetAngles[i];
            } else {
                this.jointAngles[i] += diff * factor;
                done = false;
            }
        }
        if (this.urdfRobot && this.urdfRobot.setJointValue) {
            this.applyUrdfAngles(this.jointAngles);
        } else if (this.jointConfigs && this.jointConfigs.length > 0) {
            this.updateArmGeometry();
        }
        this.updateToolMountVisual();
        if (typeof this.onAnimationStep === 'function') {
            this.onAnimationStep(this.jointAngles.slice());
        }
        if (done) {
            this.animating = false;
        }
    }

    /**
     * Draws or updates a simple spherical working envelope based on max reach (in mm).
     * The sphere is centered at the base (0,0,0) in URDF space, which corresponds to
     * (0,0,0) in this Three.js scene as well.
     * @param {number} maxReachMm - Approximate maximum reach radius in millimetres
     */
    updateWorkspaceEnvelope(maxReachMm) {
        if (!this.workspaceGroup) {
            return;
        }

        // This gets called on every live status update (10x/second) but
        // maxReachMm only actually changes when the URDF/kinematics config
        // does - rebuilding an identical 32x24-segment sphere every single
        // call was the single biggest contributor to a GPU memory leak that
        // could exhaust a Pi's RAM+swap within a few hours. Skip the rebuild
        // (and the leak) when nothing has actually changed.
        if (maxReachMm === this.lastWorkspaceMaxReachMm) {
            return;
        }
        this.lastWorkspaceMaxReachMm = maxReachMm;

        // Clear previous envelope
        this.clearGroup(this.workspaceGroup);

        if (!maxReachMm || maxReachMm <= 0) {
            return;
        }

        // In this scene, 1 unit ≈ 1 mm (grid is 500 units wide).
        const radius = maxReachMm;

        const geometry = new THREE.SphereGeometry(radius, 32, 24);
        const material = new THREE.MeshBasicMaterial({
            color: 0x3498db,
            opacity: 0.08,
            transparent: true,
            wireframe: false
        });
        const sphere = new THREE.Mesh(geometry, material);
        sphere.position.set(0, 0, 0);
        this.workspaceGroup.add(sphere);
    }

    /**
     * Shows or hides the working envelope group.
     * @param {boolean} visible
     */
    setEnvelopeVisible(visible) {
        if (this.workspaceGroup) {
            this.workspaceGroup.visible = !!visible;
        }
    }
    
    /**
     * Checks if two angle arrays are approximately equal
     * @param {Array} angles1 - First angle array
     * @param {Array} angles2 - Second angle array
     * @returns {boolean} True if angles are approximately equal
     */
    anglesAreEqual(angles1, angles2) {
        if (angles1.length !== angles2.length) {
            return false;
        }
        const threshold = 0.1; // 0.1 degree threshold
        for (let i = 0; i < angles1.length; i++) {
            if (Math.abs(angles1[i] - angles2[i]) > threshold) {
                return false;
            }
        }
        return true;
    }
    
    /**
     * Updates the arm geometry based on current animated angles using URDF
     */
    updateArmGeometry() {
        if (!this.scene || !this.robotArm) {
            return;
        }

        // Clear existing arm
        this.clearGroup(this.robotArm);

        // Build the arm from base to end effector using URDF transformations
        let currentTransform = new THREE.Matrix4();
        currentTransform.identity();

        // Create base
        const baseGeometry = new THREE.CylinderGeometry(30, 30, RobotArm3D.BASE_TOP_Y_MM, 32);
        const baseMaterial = new THREE.MeshStandardMaterial({ color: 0x666666 });
        const base = new THREE.Mesh(baseGeometry, baseMaterial);
        base.position.y = RobotArm3D.BASE_TOP_Y_MM / 2;
        this.robotArm.add(base);

        // Track positions for drawing links
        // Start with base position (top of base cylinder)
        const baseTopPosition = new THREE.Vector3(0, RobotArm3D.BASE_TOP_Y_MM, 0); // Base top in mm
        const positions = [baseTopPosition.clone()];

        // Start transformation from base_link origin
        // Translate to base top
        // Note: We'll handle coordinate system mapping in the joint transformations
        const baseOffset = new THREE.Matrix4();
        baseOffset.makeTranslation(0, RobotArm3D.BASE_TOP_Y_MM, 0); // Start from base top
        currentTransform.multiply(baseOffset);

        // Process each joint using URDF transformations
        // Standard URDF forward kinematics: work in URDF coordinate space, then transform to Three.js at the end
        // Track which revolute joint index we're on (for angle array)
        let revoluteJointIndex = 0;

        // Get canonical kinematics joints (these always include zeroOffsetDegrees)
        let kinematicsJoints = null;
        if (typeof robotKinematics !== 'undefined' && robotKinematics.isConfigured()) {
            kinematicsJoints = robotKinematics.getJointConfigs() || null;
        }
        console.log('[3D view] zero_offset check: robotKinematics defined=', typeof robotKinematics !== 'undefined', ', configured=', (robotKinematics && robotKinematics.isConfigured()), ', kinematicsJoints count=', kinematicsJoints ? kinematicsJoints.length : 0);
        if (kinematicsJoints) {
            kinematicsJoints.forEach(function (j, idx) {
                if (j && typeof j.zeroOffsetDegrees === 'number') {
                    console.log('[3D view] kinematics joint', idx, '"' + (j.name || '?') + '" zeroOffsetDegrees =', j.zeroOffsetDegrees);
                }
            });
        }
        
        // Work in URDF coordinate space first (using row-major matrices like urdfpy)
        // We'll use arrays and convert to Three.js matrices at the end
        let urdfTransform = [
            [1, 0, 0, 0],
            [0, 1, 0, 0],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ];
        
        // Helper function to multiply two 4x4 matrices (row-major)
        const multiplyMatrices = (m1, m2) => {
            const result = [[0,0,0,0], [0,0,0,0], [0,0,0,0], [0,0,0,0]];
            for (let i = 0; i < 4; i++) {
                for (let j = 0; j < 4; j++) {
                    for (let k = 0; k < 4; k++) {
                        result[i][j] += m1[i][k] * m2[k][j];
                    }
                }
            }
            return result;
        };
        
        for (let i = 0; i < this.jointConfigs.length; i++) {
            const joint = this.jointConfigs[i];
            if (!joint) continue;

            // Get current joint angle (only for revolute joints)
            let jointAngle = 0;
            if (joint.type === 'revolute') {
                const uiAngle = this.jointAngles[revoluteJointIndex] || 0;
                revoluteJointIndex++;
                // Apply zero-offset from kinematics (parsed URDF); use canonical list so offset is never lost
                const kinJoint = kinematicsJoints && kinematicsJoints[revoluteJointIndex - 1];
                const offset = (kinJoint && typeof kinJoint.zeroOffsetDegrees === 'number') ? kinJoint.zeroOffsetDegrees : 0;
                jointAngle = uiAngle + offset;
                if (offset !== 0) {
                    console.log('[3D view] revolute', (joint.name || ('J' + revoluteJointIndex)), ': UI angle =', uiAngle, ', offset =', offset, ', effective angle =', jointAngle);
                }
            }
            const jointAngleRad = (jointAngle * Math.PI) / 180;

            // Step 1: Apply origin transformation (xyz + rpy from URDF)
            // Use the standard URDF transformation functions
            const originMatrix = originToMatrix(joint.origin);
            urdfTransform = multiplyMatrices(urdfTransform, originMatrix);

            // Step 2: Apply joint rotation around the axis (only for revolute joints)
            if (joint.type === 'revolute') {
                const rotationMatrix = axisRotationMatrix(joint.axis, jointAngleRad);
                urdfTransform = multiplyMatrices(urdfTransform, rotationMatrix);
            }
            
            // Convert URDF transform (row-major) to Three.js Matrix4 (column-major)
            // URDF: X=forward, Y=left, Z=up
            // Three.js: X=right, Y=up, Z=forward
            // Mapping: URDF(X,Y,Z) -> Three.js(Y,Z,X)
            const urdfPos = {
                x: urdfTransform[0][3],
                y: urdfTransform[1][3],
                z: urdfTransform[2][3]
            };
            
            // Map position: URDF (X,Y,Z) -> Three.js (Y, Z, X) in millimeters
            // (proper rotation - see urdfDirToThree()).
            const threePos = new THREE.Vector3(
                urdfPos.y * 1000,   // URDF Y -> Three.js X (mm)
                urdfPos.z * 1000,   // URDF Z -> Three.js Y (mm)
                urdfPos.x * 1000    // URDF X -> Three.js Z (mm)
            );

            // Extract rotation matrix from URDF transform
            const urdfRot = [
                [urdfTransform[0][0], urdfTransform[0][1], urdfTransform[0][2]],
                [urdfTransform[1][0], urdfTransform[1][1], urdfTransform[1][2]],
                [urdfTransform[2][0], urdfTransform[2][1], urdfTransform[2][2]]
            ];
            
            // Map rotation matrix: URDF -> Three.js coordinate system
            // URDF basis vectors -> Three.js basis vectors
            // URDF X (1,0,0) -> Three.js Z (0,0,1)
            // URDF Y (0,1,0) -> Three.js X (1,0,0)
            // URDF Z (0,0,1) -> Three.js Y (0,1,0)
            const threeRot = new THREE.Matrix4();
            threeRot.set(
                urdfRot[1][0],  urdfRot[1][1],  urdfRot[1][2],  0,  // URDF Y -> Three.js X
                urdfRot[2][0],  urdfRot[2][1],  urdfRot[2][2],  0,  // URDF Z -> Three.js Y
                urdfRot[0][0],  urdfRot[0][1],  urdfRot[0][2],  0,  // URDF X -> Three.js Z
                0,              0,              0,              1
            );
            
            // Combine position and rotation
            currentTransform = new THREE.Matrix4();
            currentTransform.copy(threeRot);
            currentTransform.setPosition(threePos);
            
            // Also add base offset
            const baseOffset = new THREE.Matrix4();
            baseOffset.makeTranslation(0, RobotArm3D.BASE_TOP_Y_MM, 0);
            currentTransform.premultiply(baseOffset);

            // Extract position from transformation matrix
            const jointPosition = new THREE.Vector3();
            jointPosition.setFromMatrixPosition(currentTransform);
            
            // Store this position - kept unconditionally (even for fixed
            // joints we don't draw below) since later joints' positions are
            // computed relative to this chain of transforms.
            positions.push(jointPosition.clone());

            // Get the previous position
            const prevPosition = positions[i];
            const currentPosition = positions[i + 1];

            // Fixed joints (tool_mount, the active end tool) aren't drawn
            // here - updateToolMountVisual() draws the joint-6 -> mount ->
            // tip chain on its own, so there's exactly one line from the
            // arm's end to the tool's tip instead of two overlapping ones.
            if (joint.type === 'fixed') {
                continue;
            }

            // Create joint (sphere) at current position
            const jointGeometry = new THREE.SphereGeometry(RobotArm3D.JOINT_SPHERE_RADIUS, 16, 16);
            const jointMaterial = new THREE.MeshStandardMaterial({
                color: i === 0 ? 0x3498db : 0x2ecc71
            });
            const jointMesh = new THREE.Mesh(jointGeometry, jointMaterial);
            jointMesh.position.copy(currentPosition);
            this.robotArm.add(jointMesh);

            // Create link (cylinder) from previous position to current position.
            // If the joint origins are the same (very short segment), we still draw
            // a small stub so all joints are visible.
            const linkDirection = new THREE.Vector3().subVectors(currentPosition, prevPosition);
            let linkLength = linkDirection.length();

            let linkGeometry;
            const linkMaterial = new THREE.MeshStandardMaterial({ color: 0x95a5a6 });
            const link = new THREE.Mesh(undefined, linkMaterial);

            if (linkLength > 1.0) {
                // Normal link between two different points
                linkGeometry = new THREE.CylinderGeometry(8, 8, linkLength, 16);
                link.geometry = linkGeometry;

                // Position link at the midpoint between previous and current position
                link.position.copy(prevPosition);
                link.position.add(linkDirection.clone().multiplyScalar(0.5));

                // Rotate link to point from previous to current position
                link.lookAt(currentPosition);
                link.rotateX(Math.PI / 2);
            } else {
                // Very short / zero-length segment: draw a small vertical stub
                const stubLength = 20;
                linkGeometry = new THREE.CylinderGeometry(8, 8, stubLength, 16);
                link.geometry = linkGeometry;

                link.position.copy(currentPosition);
                // Default cylinder is along Y axis, so no extra rotation needed
            }

            this.robotArm.add(link);
        }

        // End effector at tool tip is drawn in updateToolMountVisual() when URDF has a tool mount.
        const hasToolMount = typeof robotKinematics !== 'undefined' &&
            robotKinematics &&
            robotKinematics.fixedToolJoints &&
            robotKinematics.fixedToolJoints.length > 0;

        if (positions.length > 1 && !hasToolMount) {
            const endEffectorPos = positions[positions.length - 1];
            const endEffectorGeometry = new THREE.ConeGeometry(10, 20, 16);
            const endEffectorMaterial = new THREE.MeshStandardMaterial({ color: 0xe74c3c });
            const endEffector = new THREE.Mesh(endEffectorGeometry, endEffectorMaterial);
            endEffector.position.copy(endEffectorPos);
            endEffector.rotateX(Math.PI);
            this.robotArm.add(endEffector);
        }

        console.log(`3D visualization updated with ${this.jointConfigs.length} joints`);
    }


    /**
     * Handles window resize
     */
    onWindowResize() {
        if (!this.container || !this.camera || !this.renderer) {
            return;
        }

        const width = this.container.clientWidth;
        const height = this.container.clientHeight;
        const aspect = width / height;

        if (this.camera.isOrthographicCamera) {
            const halfWidth = this.orthoHalfHeight * aspect;
            this.camera.left = -halfWidth;
            this.camera.right = halfWidth;
            this.camera.top = this.orthoHalfHeight;
            this.camera.bottom = -this.orthoHalfHeight;
        } else {
            this.camera.aspect = aspect;
        }
        this.camera.updateProjectionMatrix();
        this.renderer.setSize(width, height);
    }

    /**
     * Animation loop
     */
    animate() {
        this.animationId = requestAnimationFrame(() => this.animate());
        
        // Ease displayed joint angles towards the target when update() requested animation.
        // (Real-robot updates snap directly in update().)
        const now = performance.now();
        const dt = Math.min((now - (this.lastAnimateTime || now)) / 1000, 0.1);
        this.lastAnimateTime = now;
        if (this.animating) {
            this.stepAnimation(dt);
        }

        this.renderer.render(this.scene, this.camera);
    }

    /**
     * Sets camera position (and optionally the camera target height)
     * @param {number} x - X position
     * @param {number} y - Y position
     * @param {number} z - Z position
     * @param {number} [targetY] - Optional Y position for the point the camera looks at
     */
    setCameraPosition(x, y, z, targetY) {
        if (this.camera) {
            this.camera.position.set(x, y, z);
            if (typeof targetY === 'number') {
                this.cameraTarget.set(0, targetY, 0);
            }
            this.camera.lookAt(this.cameraTarget);
        }
    }

    /**
     * Updates dead zone boxes in the 3D scene.
     * @param {Array} zones - Array of {name, minX, maxX, minY, maxY, minZ, maxZ, enabled}
     * Coordinates are in URDF mm (X forward, Y left, Z up).
     */
    updateDeadZones(zones) {
        // Ensure deadZoneGroup is initialized
        if (!this.deadZoneGroup) {
            // Try to initialize it if scene exists
            if (this.scene) {
                this.deadZoneGroup = new THREE.Group();
                this.scene.add(this.deadZoneGroup);
            } else {
                console.warn('updateDeadZones: Scene not initialized yet, cannot update dead zones');
                return;
            }
        }

        // Clear existing boxes
        this.clearGroup(this.deadZoneGroup);

        if (!zones || zones.length === 0) {
            return;
        }

        let addedCount = 0;
        zones.forEach((zone, index) => {
            if (!zone) {
                console.warn(`updateDeadZones: Zone at index ${index} is null or undefined`);
                return;
            }
            
            if (!zone.enabled) {
                // Skip disabled zones but log for debugging
                console.log(`updateDeadZones: Skipping disabled zone "${zone.name || 'unnamed'}"`);
                return;
            }

            const minX = zone.minX;
            const maxX = zone.maxX;
            const minY = zone.minY;
            const maxY = zone.maxY;
            const minZ = zone.minZ;
            const maxZ = zone.maxZ;

            // Check for null/undefined values
            if (
                minX == null || maxX == null ||
                minY == null || maxY == null ||
                minZ == null || maxZ == null
            ) {
                console.warn(`updateDeadZones: Zone "${zone.name || 'unnamed'}" has null/undefined values. minX=${minX}, maxX=${maxX}, minY=${minY}, maxY=${maxY}, minZ=${minZ}, maxZ=${maxZ}`);
                return;
            }

            // Check for valid ranges (max should be >= min)
            if (maxX < minX || maxY < minY || maxZ < minZ) {
                console.warn(`updateDeadZones: Zone "${zone.name || 'unnamed'}" has invalid range (max < min)`);
                return;
            }

            const centerX = (minX + maxX) / 2;
            const centerY = (minY + maxY) / 2;
            const centerZ = (minZ + maxZ) / 2;

            const sizeX_urdf = Math.abs(maxX - minX);
            const sizeY_urdf = Math.abs(maxY - minY);
            const sizeZ_urdf = Math.abs(maxZ - minZ);

            // Skip zones with zero or negative size
            if (sizeX_urdf <= 0 || sizeY_urdf <= 0 || sizeZ_urdf <= 0) {
                console.warn(`updateDeadZones: Zone "${zone.name || 'unnamed'}" has zero or negative size`);
                return;
            }

            // Same URDF -> scene mapping (and base lift) as the arm itself,
            // so a zone sits where the joints/tool actually pass through it.
            const threeCenter = this.urdfMmToThreePos({ x: centerX, y: centerY, z: centerZ });

            const threeSize = {
                x: sizeY_urdf, // scene X span corresponds to URDF Y
                y: sizeZ_urdf, // scene Y span corresponds to URDF Z
                z: sizeX_urdf  // scene Z span corresponds to URDF X
            };

            try {
                const geometry = new THREE.BoxGeometry(threeSize.x, threeSize.y, threeSize.z);
                const material = new THREE.MeshStandardMaterial({
                    color: 0xff0000,
                    transparent: true,
                    opacity: 0.2
                });

                const box = new THREE.Mesh(geometry, material);
                box.position.copy(threeCenter);
                // Store zone info for debugging
                box.userData = { zoneName: zone.name || 'unnamed', zoneId: zone.id };
                this.deadZoneGroup.add(box);

                // The translucent fill alone is easy to lose against the
                // table and the arm, so outline the cuboid's twelve edges
                // in a solid, brighter red. (WebGL ignores linewidth, so
                // boldness comes from full opacity and a vivid colour.)
                const edges = new THREE.LineSegments(
                    new THREE.EdgesGeometry(geometry),
                    new THREE.LineBasicMaterial({ color: 0xff1a1a, transparent: false, depthTest: true })
                );
                edges.position.copy(threeCenter);
                edges.userData = { zoneName: zone.name || 'unnamed', zoneId: zone.id, isEdge: true };
                this.deadZoneGroup.add(edges);
                addedCount++;
            } catch (error) {
                console.error(`updateDeadZones: Error creating box for zone "${zone.name || 'unnamed'}":`, error);
            }
        });
        
        console.log(`updateDeadZones: Added ${addedCount} dead zone(s) to 3D visualization`);
    }

    /**
     * Show/hide dead zones group
     */
    setDeadZonesVisible(visible) {
        if (this.deadZoneGroup) {
            this.deadZoneGroup.visible = !!visible;
        }
    }

    /**
     * Updates stored position markers in the 3D scene.
     * @param {Array} points - Array of {label, x, y, z} in URDF mm.
     */
    updateStoredPositions(points) {
        if (!this.storedPositionsGroup) return;

        // Clear existing markers
        this.clearGroup(this.storedPositionsGroup);

        if (!points || points.length === 0) {
            return;
        }

        points.forEach(point => {
            if (!point) return;
            const x = point.x;
            const y = point.y;
            const z = point.z;
            if (x == null || y == null || z == null) return;

            // Same URDF -> scene mapping (and base lift) as the arm itself,
            // so a marker sits exactly where the tool tip was when it was stored.
            const threePos = this.urdfMmToThreePos({ x: x, y: y, z: z });

            const geom = new THREE.SphereGeometry(5, 12, 12);
            const mat = new THREE.MeshStandardMaterial({ color: 0x00ff00 });
            const marker = new THREE.Mesh(geom, mat);
            marker.position.copy(threePos);
            this.storedPositionsGroup.add(marker);
        });
    }

    /**
     * Show/hide stored positions group
     */
    setStoredPositionsVisible(visible) {
        if (this.storedPositionsGroup) {
            this.storedPositionsGroup.visible = !!visible;
        }
    }

    /**
     * Updates the end effector movement trace.
     * @param {Array} points - Array of { x, y, z } in URDF mm.
     */
    updateEndEffectorTrace(points) {
        if (!this.movementTraceEndEffectorGroup) {
            return;
        }

        // Clear existing trace
        this.clearGroup(this.movementTraceEndEffectorGroup);

        if (!points || points.length < 2) {
            return;
        }

        // Build a line through all points
        const positionsArray = [];

        for (let i = 0; i < points.length; i++) {
            const p = points[i];
            if (!p) {
                continue;
            }

            const x = typeof p.x === 'number' ? p.x : 0;
            const y = typeof p.y === 'number' ? p.y : 0;
            const z = typeof p.z === 'number' ? p.z : 0;

            // Same URDF -> scene mapping (and base lift) as the arm itself.
            const threePos = this.urdfMmToThreePos({ x: x, y: y, z: z });
            positionsArray.push(threePos.x, threePos.y, threePos.z);
        }

        if (positionsArray.length < 6) {
            // Not enough points to draw a line
            return;
        }

        const geometry = new THREE.BufferGeometry();
        const positionsFloat32 = new Float32Array(positionsArray);
        geometry.setAttribute('position', new THREE.BufferAttribute(positionsFloat32, 3));

        const material = new THREE.LineBasicMaterial({
            color: 0xffff00 // Yellow line for end effector
        });

        const line = new THREE.Line(geometry, material);
        this.movementTraceEndEffectorGroup.add(line);
    }

    /**
     * Updates the per‑joint movement traces.
     * @param {Array<Array>} jointPoints - Array of arrays. Each inner array is a list of { x, y, z } in URDF mm for one joint.
     */
    updateJointTraces(jointPoints) {
        if (!this.movementTraceJointsGroup) {
            return;
        }

        // Clear existing traces
        this.clearGroup(this.movementTraceJointsGroup);

        if (!jointPoints || !Array.isArray(jointPoints) || jointPoints.length === 0) {
            return;
        }

        // Simple colour list for different joints
        const colors = [
            0xff0000, // red
            0x00ff00, // green
            0x0000ff, // blue
            0xff00ff, // magenta
            0x00ffff, // cyan
            0xffff00  // yellow
        ];

        for (let j = 0; j < jointPoints.length; j++) {
            const points = jointPoints[j];
            if (!points || !Array.isArray(points) || points.length < 2) {
                continue;
            }

            const positionsArray = [];

            for (let i = 0; i < points.length; i++) {
                const p = points[i];
                if (!p) {
                    continue;
                }

                const x = typeof p.x === 'number' ? p.x : 0;
                const y = typeof p.y === 'number' ? p.y : 0;
                const z = typeof p.z === 'number' ? p.z : 0;

                // Same URDF -> scene mapping (and base lift) as the arm itself.
                const threePos = this.urdfMmToThreePos({ x: x, y: y, z: z });
                positionsArray.push(threePos.x, threePos.y, threePos.z);
            }

            if (positionsArray.length < 6) {
                continue;
            }

            const geometry = new THREE.BufferGeometry();
            const positionsFloat32 = new Float32Array(positionsArray);
            geometry.setAttribute('position', new THREE.BufferAttribute(positionsFloat32, 3));

            const colorIndex = j % colors.length;
            const material = new THREE.LineBasicMaterial({
                color: colors[colorIndex]
            });

            const line = new THREE.Line(geometry, material);
            this.movementTraceJointsGroup.add(line);
        }
    }

    /**
     * Show/hide end effector trace.
     * @param {boolean} visible
     */
    setEndEffectorTraceVisible(visible) {
        if (this.movementTraceEndEffectorGroup) {
            this.movementTraceEndEffectorGroup.visible = !!visible;
        }
    }

    /**
     * Show/hide joint traces.
     * @param {boolean} visible
     */
    setJointTracesVisible(visible) {
        if (this.movementTraceJointsGroup) {
            this.movementTraceJointsGroup.visible = !!visible;
        }
    }

    /**
     * Clears all stored movement trace geometry (end effector and joint traces).
     */
    clearMovementTraces() {
        this.clearGroup(this.movementTraceEndEffectorGroup);
        this.clearGroup(this.movementTraceJointsGroup);
    }

    /**
     * Resets camera to default view
     */
    resetCamera() {
        this.setCameraPosition(300, 300, 300, 150);
    }

    /**
     * Switches between perspective and orthographic projection, keeping the
     * current viewing position/angle so the switch doesn't reset the view.
     * @param {'perspective'|'orthographic'} mode
     */
    setCameraProjection(mode) {
        if (!this.camera || !this.renderer || !this.container) return;
        if (mode !== 'perspective' && mode !== 'orthographic') return;
        if (mode === this.cameraMode) return;

        const width = this.container.clientWidth;
        const height = this.container.clientHeight;
        if (width === 0 || height === 0) return;
        const aspect = width / height;

        const oldPosition = this.camera.position.clone();
        // How far the camera currently is from what it's looking at - used
        // to size the orthographic frustum so the scene appears roughly the
        // same size at the moment of switching, rather than jumping to some
        // arbitrary default zoom level.
        const distance = oldPosition.distanceTo(this.cameraTarget) || 1;

        let newCamera;
        if (mode === 'orthographic') {
            const fovRad = (RobotArm3D.CAMERA_FOV_DEG * Math.PI) / 180;
            this.orthoHalfHeight = distance * Math.tan(fovRad / 2);
            const halfWidth = this.orthoHalfHeight * aspect;
            newCamera = new THREE.OrthographicCamera(
                -halfWidth, halfWidth, this.orthoHalfHeight, -this.orthoHalfHeight, 0.1, 5000
            );
        } else {
            newCamera = new THREE.PerspectiveCamera(RobotArm3D.CAMERA_FOV_DEG, aspect, 0.1, 5000);
        }

        newCamera.position.copy(oldPosition);
        newCamera.up.copy(this.camera.up);
        newCamera.lookAt(this.cameraTarget);

        this.camera = newCamera;
        this.cameraMode = mode;
    }

    /**
     * Toggles between perspective and orthographic projection.
     * @returns {'perspective'|'orthographic'} the mode now in effect
     */
    toggleCameraProjection() {
        this.setCameraProjection(this.cameraMode === 'perspective' ? 'orthographic' : 'perspective');
        return this.cameraMode;
    }

    /**
     * Cleans up resources
     */
    dispose() {
        if (this.animationId) {
            cancelAnimationFrame(this.animationId);
        }
        if (this.renderer) {
            this.renderer.dispose();
        }
    }
}

