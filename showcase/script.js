
/*
 *   Source [script.js]
 */

// A static page can't list a folder, so photos are found by name: images/1.jpg, images/2.png, ...
// Numbering must start at 1 with no gaps; the first missing number ends the search.
const IMAGE_FOLDER     = "images/";
const IMAGE_EXTENSIONS = ["jpg", "jpeg", "png", "webp", "gif", "JPG", "JPEG", "PNG"];
const MAX_IMAGES       = 50;
const MIN_IMAGES       = 2;   // the showcase needs at least two photos

const gallery     = document.getElementById("gallery");
const lightbox    = document.getElementById("lightbox");
const lightboxImg = lightbox.querySelector("img");

function loadImage(src) {
	return new Promise((resolve) => {
		const img = new Image();
		img.onload  = () => resolve(img);
		img.onerror = () => resolve(null);
		img.src = src;
	});
}

async function findImage(number) {
	for (const extension of IMAGE_EXTENSIONS) {
		const img = await loadImage(`${IMAGE_FOLDER}${number}.${extension}`);
		if (img) return img;
	}
	return null;
}

function addStub(number) {
	const stub = document.createElement("div");
	stub.className = "stub";
	stub.textContent = `Photo coming soon: drop it in showcase/images/ as ${number}.jpg`;
	gallery.appendChild(stub);
}

async function fillGallery() {
	let imageCount = 0;

	for (let number = 1; number <= MAX_IMAGES; number++) {
		const img = await findImage(number);
		if (!img) break;

		img.alt = `Project photo ${number}`;
		img.onclick = () => {
			lightboxImg.src = img.src;
			lightbox.hidden = false;
		};
		gallery.appendChild(img);
		imageCount++;
	}

	for (let number = imageCount + 1; number <= MIN_IMAGES; number++) {
		addStub(number);
	}
}

lightbox.onclick = () => { lightbox.hidden = true; };
document.addEventListener("keydown", (event) => {
	if (event.key === "Escape") lightbox.hidden = true;
});

fillGallery();
