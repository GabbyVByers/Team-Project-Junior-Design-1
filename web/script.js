
/*
 *   Source [script.js]
 */

const ESP32_IP = "192.168.1.224";  // paste the IP printed on the serial monitor

// World units are meters, z is up. Matches the device's level frame.
const CUBE   = 0.05;               // cube edge length
const AXIS   = 0.15;               // axis line length
const GRID   = 0.1;                // grid spacing
const EXTENT = 5;                  // grid half-width (reads as an infinite plane)
const TARGET = [0, 0, 0.25];       // point the camera orbits around and looks at
const PITCH  = 0.36;               // camera elevation above the horizon, radians
const NEAR   = 0.05;
const CENTER = [0, 0, CUBE / 2];   // cube center; the cube rests on the plane at the origin
const LIDAR_AXIS = [1, 0, 0];      // device axis the lidar points along (red = x, green = y, blue = z)

const canvas = document.getElementById("view");
const ctx = canvas.getContext("2d");
const status = document.getElementById("status");

const add   = (a, b) => a.map((v, i) => v + b[i]);
const sub   = (a, b) => a.map((v, i) => v - b[i]);
const scale = (a, s) => a.map(v => v * s);
const dot   = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const unit  = (a) => scale(a, 1 / Math.hypot(...a));

// Rotates v by unit quaternion [w, x, y, z]
function rotate([w, ...u], v) {
	const t = scale(cross(u, v), 2);
	return add(add(v, scale(t, w)), cross(u, t));
}

// Orbit camera: spins about the vertical axis through TARGET (middle-drag), zooms with the wheel
let cameraYaw = -0.93, cameraDistance = 2.1;
let camera, forward, right, up;

function updateCamera() {
	const offset = [Math.cos(PITCH) * Math.cos(cameraYaw), Math.cos(PITCH) * Math.sin(cameraYaw), Math.sin(PITCH)];
	camera  = add(TARGET, scale(offset, cameraDistance));
	forward = scale(offset, -1);
	right   = unit(cross(forward, [0, 0, 1]));
	up      = cross(right, forward);
}
updateCamera();

function toCamera(p) {
	const d = sub(p, camera);
	return [dot(d, right), dot(d, up), dot(d, forward)];
}

// Camera space -> canvas pixels
function project(p) {
	const f = 1.2 * Math.min(canvas.width, canvas.height);
	return [canvas.width / 2 + f * p[0] / p[2], canvas.height / 2 - f * p[1] / p[2]];
}

function line(a, b, color, width = 1) {
	a = toCamera(a);
	b = toCamera(b);
	if (a[2] < NEAR && b[2] < NEAR) return;
	if (a[2] < NEAR) a = add(b, scale(sub(a, b), (b[2] - NEAR) / (b[2] - a[2])));
	if (b[2] < NEAR) b = add(a, scale(sub(b, a), (a[2] - NEAR) / (a[2] - b[2])));

	ctx.strokeStyle = color;
	ctx.lineWidth = width;
	ctx.beginPath();
	ctx.moveTo(...project(a));
	ctx.lineTo(...project(b));
	ctx.stroke();
}

function dot2d(p, color) {
	const c = toCamera(p);
	if (c[2] < NEAR) return;
	const [x, y] = project(c);
	ctx.fillStyle = color;
	ctx.fillRect(x - 1, y - 1, 2, 2);
}

function draw() {
	canvas.width = window.innerWidth;
	canvas.height = window.innerHeight;

	for (let k = -EXTENT / GRID; k <= EXTENT / GRID; k++) {
		const i = k * GRID;
		line([i, -EXTENT, 0], [i, EXTENT, 0], "#ddd");
		line([-EXTENT, i, 0], [EXTENT, i, 0], "#ddd");
	}

	for (const p of points) dot2d(p, "#06c");

	if (hit) line(CENTER, hit, "rgba(0, 102, 204, 0.3)");

	const corner = (i) => add(CENTER, rotate(orientation, [i & 1, (i >> 1) & 1, (i >> 2) & 1].map(c => (c - 0.5) * CUBE)));

	for (let i = 0; i < 8; i++) {
		for (const bit of [1, 2, 4]) {
			if (!(i & bit)) line(corner(i), corner(i | bit), "#333", 2);
		}
	}

	line(CENTER, add(CENTER, rotate(orientation, [AXIS, 0, 0])), "red", 2);
	line(CENTER, add(CENTER, rotate(orientation, [0, AXIS, 0])), "green", 2);
	line(CENTER, add(CENTER, rotate(orientation, [0, 0, AXIS])), "blue", 2);
}

// Lidar hits accumulate for as long as the page stays connected (kept in memory only)
let points = [];
let orientation = [1, 0, 0, 0];
let hit = null;  // latest lidar hit, or null if there's no reading
draw();
window.onresize = draw;

// Middle-drag left/right spins the view about the vertical axis; the wheel zooms
let spinning = false;
canvas.addEventListener("mousedown", (e) => {
	if (e.button === 1) {
		spinning = true;
		e.preventDefault();  // stop the browser's middle-click autoscroll
	}
});
window.addEventListener("mouseup", (e) => { if (e.button === 1) spinning = false; });
window.addEventListener("mousemove", (e) => {
	if (!spinning) return;
	cameraYaw -= e.movementX * 0.01;
	updateCamera();
	draw();
});
canvas.addEventListener("wheel", (e) => {
	e.preventDefault();
	cameraDistance = Math.min(Math.max(cameraDistance * Math.exp(e.deltaY * 0.001), 0.3), 20);
	updateCamera();
	draw();
}, { passive: false });

// Point clouds are saved as plain CSV: one "x,y,z" line per dot, in meters, with no header
async function savePoints() {
	const blob = new Blob(points.map(p => p.map(n => n.toFixed(4)).join(",") + "\n"), { type: "text/csv" });

	// Browsers that can't ask where to save (e.g. Firefox) download the file instead
	if (!window.showSaveFilePicker) {
		const link = document.createElement("a");
		link.href = URL.createObjectURL(blob);
		link.download = "points.csv";
		link.click();
		setTimeout(() => URL.revokeObjectURL(link.href), 1000);
		return;
	}

	try {
		const file = await window.showSaveFilePicker({
			suggestedName: "points.csv",
			types: [{ description: "CSV file", accept: { "text/csv": [".csv"] } }],
		});
		const writer = await file.createWritable();
		await writer.write(blob);
		await writer.close();
	} catch (e) {
		if (e.name !== "AbortError") alert(`Couldn't save the file: ${e.message}`);  // AbortError = canceled
	}
}

// Replaces the current dots, but only once the whole file has been read and checked
async function loadPoints(file) {
	try {
		const lines = (await file.text()).split(/\r?\n/).filter(line => line.trim() !== "");
		points = lines.map((line, i) => {
			const cells = line.split(",");
			const point = cells.map(Number);
			if (point.length !== 3 || cells.some(c => c.trim() === "") || !point.every(Number.isFinite)) {
				throw new Error(`"${line.slice(0, 40)}" (point ${i + 1}) isn't in x,y,z format`);
			}
			return point;
		});
		draw();
	} catch (e) {
		alert(`Couldn't load the file: ${e.message}`);
	}
}

const fileInput = document.getElementById("file");
document.getElementById("save").onclick = savePoints;
document.getElementById("load").onclick = () => {
	fileInput.value = "";  // so choosing the same file again still counts as a change
	fileInput.click();
};
fileInput.onchange = () => { if (fileInput.files.length > 0) loadPoints(fileInput.files[0]); };

const ws = new WebSocket(`ws://${ESP32_IP}/ws`);
let connected = false;
ws.onopen    = () => {
	connected = true;
	status.textContent = "Connected";
};
ws.onclose   = () => {
	status.textContent = "Disconnected - refresh to retry";
	if (connected) points = [];  // if it never connected, keep any dots loaded from a file
	draw();
};
ws.onmessage = (e) => {
	const v = e.data.split(" ").map(Number);  // qw qx qy qz d (d = 0: no reading)
	const distance = v[4];
	orientation = v.slice(0, 4);

	hit = null;
	if (distance > 0) {
		hit = add(CENTER, rotate(orientation, scale(LIDAR_AXIS, distance)));
		points.push(hit);
	}

	draw();
};
