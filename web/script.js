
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
const NEAR   = 0.05;               // anything closer to the camera than this isn't drawn
const CENTER = [0, 0, CUBE / 2];   // cube center; the cube rests on the plane at the origin
const LIDAR_AXIS = [1, 0, 0];      // device axis the lidar points along (red = x, green = y, blue = z)
const MIDDLE_MOUSE_BUTTON = 1;

const canvas = document.getElementById("view");
const ctx = canvas.getContext("2d");
const status = document.getElementById("status");
const fileInput = document.getElementById("file");

const add   = (a, b) => a.map((v, i) => v + b[i]);
const sub   = (a, b) => a.map((v, i) => v - b[i]);
const scale = (a, s) => a.map(v => v * s);
const dot   = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const unit  = (a) => scale(a, 1 / Math.hypot(...a));

function rotateByQuaternion([w, ...xyz], vector) {
	const t = scale(cross(xyz, vector), 2);
	return add(add(vector, scale(t, w)), cross(xyz, t));
}

let cameraYaw = -0.93, cameraDistance = 2.1;
let camera, forward, right, up;

function updateOrbitCamera() {
	const offset = [Math.cos(PITCH) * Math.cos(cameraYaw), Math.cos(PITCH) * Math.sin(cameraYaw), Math.sin(PITCH)];
	camera  = add(TARGET, scale(offset, cameraDistance));
	forward = scale(offset, -1);
	right   = unit(cross(forward, [0, 0, 1]));
	up      = cross(right, forward);
}
updateOrbitCamera();

function worldToCamera(worldPoint) {
	const d = sub(worldPoint, camera);
	return [dot(d, right), dot(d, up), dot(d, forward)];
}

function cameraToCanvas([x, y, depth]) {
	const focalLength = 1.2 * Math.min(canvas.width, canvas.height);
	return [canvas.width / 2 + focalLength * x / depth, canvas.height / 2 - focalLength * y / depth];
}

function drawLine(worldStart, worldEnd, color, width = 1) {
	let start = worldToCamera(worldStart);
	let end   = worldToCamera(worldEnd);

	const startIsTooClose = start[2] < NEAR;
	const endIsTooClose   = end[2] < NEAR;
	const lineIsHidden    = startIsTooClose && endIsTooClose;

	if (lineIsHidden) return;
	if (startIsTooClose) start = add(end, scale(sub(start, end), (end[2] - NEAR) / (end[2] - start[2])));
	if (endIsTooClose)   end = add(start, scale(sub(end, start), (start[2] - NEAR) / (start[2] - end[2])));

	ctx.strokeStyle = color;
	ctx.lineWidth = width;
	ctx.beginPath();
	ctx.moveTo(...cameraToCanvas(start));
	ctx.lineTo(...cameraToCanvas(end));
	ctx.stroke();
}

function drawDot(worldPoint, color) {
	const cameraPoint = worldToCamera(worldPoint);
	const isTooClose = cameraPoint[2] < NEAR;
	if (isTooClose) return;

	const [x, y] = cameraToCanvas(cameraPoint);
	ctx.fillStyle = color;
	ctx.fillRect(x - 1, y - 1, 2, 2);
}

function drawScene() {
	canvas.width = window.innerWidth;
	canvas.height = window.innerHeight;

	for (let k = -EXTENT / GRID; k <= EXTENT / GRID; k++) {
		const gridOffset = k * GRID;
		drawLine([gridOffset, -EXTENT, 0], [gridOffset, EXTENT, 0], "#ddd");
		drawLine([-EXTENT, gridOffset, 0], [EXTENT, gridOffset, 0], "#ddd");
	}

	for (const point of points) drawDot(point, "#06c");

	if (latestHit) drawLine(CENTER, latestHit, "rgba(0, 102, 204, 0.3)");

	const deviceToWorld = (devicePoint) => add(CENTER, rotateByQuaternion(orientation, devicePoint));
	const cubeCorner = (i) => deviceToWorld([i & 1, (i >> 1) & 1, (i >> 2) & 1].map(c => (c - 0.5) * CUBE));

	for (let corner = 0; corner < 8; corner++) {
		for (const axisBit of [1, 2, 4]) {
			const edgeStartsHere = !(corner & axisBit);
			if (edgeStartsHere) drawLine(cubeCorner(corner), cubeCorner(corner | axisBit), "#333", 2);
		}
	}

	drawLine(CENTER, deviceToWorld([AXIS, 0, 0]), "red", 2);
	drawLine(CENTER, deviceToWorld([0, AXIS, 0]), "green", 2);
	drawLine(CENTER, deviceToWorld([0, 0, AXIS]), "blue", 2);
}

let points = [];
let orientation = [1, 0, 0, 0];
let latestHit = null;
drawScene();
window.onresize = drawScene;

let isSpinningCamera = false;
canvas.addEventListener("mousedown", (event) => {
	const isMiddleButton = event.button === MIDDLE_MOUSE_BUTTON;
	if (isMiddleButton) {
		isSpinningCamera = true;
		preventMiddleClickAutoscroll(event);
	}
});
window.addEventListener("mouseup", (event) => {
	const isMiddleButton = event.button === MIDDLE_MOUSE_BUTTON;
	if (isMiddleButton) isSpinningCamera = false;
});
window.addEventListener("mousemove", (event) => {
	if (!isSpinningCamera) return;
	cameraYaw -= event.movementX * 0.01;
	updateOrbitCamera();
	drawScene();
});
canvas.addEventListener("wheel", (event) => {
	event.preventDefault();
	cameraDistance = Math.min(Math.max(cameraDistance * Math.exp(event.deltaY * 0.001), 0.3), 20);
	updateOrbitCamera();
	drawScene();
}, { passive: false });

function preventMiddleClickAutoscroll(event) {
	event.preventDefault();
}

async function savePointsAsCsv() {
	const csvLines = points.map(point => point.map(n => n.toFixed(4)).join(",") + "\n");
	const csvBlob = new Blob(csvLines, { type: "text/csv" });

	const canAskWhereToSave = Boolean(window.showSaveFilePicker);
	if (!canAskWhereToSave) {
		downloadWithoutAsking(csvBlob);
		return;
	}

	try {
		const file = await window.showSaveFilePicker({
			suggestedName: "points.csv",
			types: [{ description: "CSV file", accept: { "text/csv": [".csv"] } }],
		});
		const writer = await file.createWritable();
		await writer.write(csvBlob);
		await writer.close();
	} catch (error) {
		const userCanceled = error.name === "AbortError";
		if (!userCanceled) alert(`Couldn't save the file: ${error.message}`);
	}
}

function downloadWithoutAsking(csvBlob) {
	const link = document.createElement("a");
	link.href = URL.createObjectURL(csvBlob);
	link.download = "points.csv";
	link.click();
	setTimeout(() => URL.revokeObjectURL(link.href), 1000);
}

async function replacePointsFromCsv(file) {
	try {
		const csvText = await file.text();
		const csvLines = csvText.split(/\r?\n/).filter(line => line.trim() !== "");
		const loadedPoints = csvLines.map(parseCsvPoint);
		points = loadedPoints;
		drawScene();
	} catch (error) {
		alert(`Couldn't load the file: ${error.message}`);
	}
}

function parseCsvPoint(line, lineIndex) {
	const cells = line.split(",");
	const point = cells.map(Number);

	const hasThreeCells = cells.length === 3;
	const hasEmptyCell  = cells.some(cell => cell.trim() === "");
	const isAllNumbers  = point.every(Number.isFinite);
	const isValidPoint  = hasThreeCells && !hasEmptyCell && isAllNumbers;

	if (!isValidPoint) {
		throw new Error(`"${line.slice(0, 40)}" (point ${lineIndex + 1}) isn't in x,y,z format`);
	}
	return point;
}

function allowChoosingSameFileAgain() {
	fileInput.value = "";
}

document.getElementById("save").onclick = savePointsAsCsv;
document.getElementById("load").onclick = () => {
	allowChoosingSameFileAgain();
	fileInput.click();
};
fileInput.onchange = () => {
	const fileWasChosen = fileInput.files.length > 0;
	if (fileWasChosen) replacePointsFromCsv(fileInput.files[0]);
};

const ws = new WebSocket(`ws://${ESP32_IP}/ws`);
let deviceWasConnected = false;
ws.onopen    = () => {
	deviceWasConnected = true;
	status.textContent = "Connected";
};
ws.onclose   = () => {
	status.textContent = "Disconnected - refresh to retry";
	if (deviceWasConnected) points = [];
	drawScene();
};
ws.onmessage = (event) => {
	const [qw, qx, qy, qz, distance] = event.data.split(" ").map(Number);
	orientation = [qw, qx, qy, qz];

	const hasLidarReading = distance > 0;
	const lidarOffset = rotateByQuaternion(orientation, scale(LIDAR_AXIS, distance));
	latestHit = hasLidarReading ? add(CENTER, lidarOffset) : null;
	if (hasLidarReading) points.push(latestHit);

	drawScene();
};
