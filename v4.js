"use strict";

const http = require("http");
const fs = require("fs");
const path = require("path");
const { SerialPort } = require("serialport");

const DEFAULT_HTTP_PORT = Number(process.env.PORT || 3200);
const DEFAULT_BAUD_RATE = 2_000_000;
const MAX_ROWS = 0; // 0 means unlimited history until CLEAR
const I_FILT_ALPHA = 0.15;

const LABELS = [
	"Faulhaber","KP_curr*10^3","KI_curr*10^3","POS","VEL","ACC","I_LIM","WIN_CNT",
	"WIN_T","ERR_LIM","Kp*10^3","Ki*10^3","Kd*10^3","FDFWD*10^-3","ZERO","HOLD"
];
const DEFS = [0,2700,1400,100000,2000,10000,2000,1,5000,200000,100000,200000,100,0,1,0];

const PACKET_WORDS = 27;
const PACKET_SIZE = PACKET_WORDS * 2;
const FRAME_MARKER = 170;

const LOCAL_ASSETS = {
	"/assets/uplot.min.css": {
		filePath: path.join(__dirname, "vendor", "uPlot.min.css"),
		contentType: "text/css; charset=utf-8",
	},
	"/assets/uplot.iife.min.js": {
		filePath: path.join(__dirname, "vendor", "uPlot.iife.min.js"),
		contentType: "application/javascript; charset=utf-8",
	},
	"/assets/html2canvas.min.js": {
		filePath: path.join(__dirname, "vendor", "html2canvas.min.js"),
		contentType: "application/javascript; charset=utf-8",
	},
};

class V2SerialService {
	constructor() {
		this.port = null;
		this.connectedPort = "";
		this.baudRate = DEFAULT_BAUD_RATE;
		this.parseBuffer = Buffer.alloc(0);
		this.rows = [];
		this.ifiltState = null;
	}

	async listPorts() {
		const ports = await SerialPort.list();
		return ports.map(port => ({
			path: port.path,
			label: [port.path, port.friendlyName || port.manufacturer].filter(Boolean).join(" - "),
		}));
	}

	async connect(portPath, baudRate = DEFAULT_BAUD_RATE) {
		if (!portPath) throw new Error("Missing serial path");
		await this.disconnect();

		this.parseBuffer = Buffer.alloc(0);
		this.ifiltState = null;
		this.connectedPort = portPath;
		this.baudRate = Number(baudRate) || DEFAULT_BAUD_RATE;

		this.port = new SerialPort({
			path: portPath,
			baudRate: this.baudRate,
			autoOpen: false,
		});

		await new Promise((resolve, reject) => {
			this.port.open(err => (err ? reject(err) : resolve()));
		});

		this.port.on("error", err => {
			console.error("Serial error:", err.message);
		});

		this.port.on("data", chunk => {
			this.parseBuffer = Buffer.concat([this.parseBuffer, chunk], this.parseBuffer.length + chunk.length);
			this.processBuffer();
		});
	}

	async disconnect() {
		if (!this.port) return;
		await new Promise(resolve => this.port.close(() => resolve()));
		this.port = null;
		this.connectedPort = "";
		this.parseBuffer = Buffer.alloc(0);
		this.ifiltState = null;
	}

	clearAllData() {
		this.rows = [];
		this.parseBuffer = Buffer.alloc(0);
		this.ifiltState = null;
	}

	sendCmd(cmdArray) {
		if (!this.port?.writable) return false;
		this.port.write(Buffer.from(cmdArray));
		return true;
	}

	sendRaw(value) {
		if (!this.port?.writable) return false;
		const b = Buffer.alloc(4);
		b.writeInt32LE(Number(value) || 0);
		this.port.write(b);
		return true;
	}

	processBuffer() {
		while (this.parseBuffer.length >= PACKET_SIZE) {
			if (this.parseBuffer[0] !== FRAME_MARKER) {
				this.parseBuffer = this.parseBuffer.slice(1);
				continue;
			}

			let checksum = 0;
			for (let i = 1; i < PACKET_SIZE - 2; i += 1) checksum = (checksum + this.parseBuffer[i]) % 256;

			if (this.parseBuffer[PACKET_SIZE - 1] !== checksum) {
				this.parseBuffer = this.parseBuffer.slice(1);
				continue;
			}

			const d = parseIncoming(this.parseBuffer);
			this.ifiltState = this.ifiltState === null
				? d.cur
				: this.ifiltState + I_FILT_ALPHA * (d.cur - this.ifiltState);

			const row = [
				d.t, d.pos, d.com_pos, d.cur, this.ifiltState,
				d.err, d.pid_p, d.pid_i, d.pid_d,
				d.vel, d.busV, d.pwm,
			];

			this.rows.push(row);
			if (MAX_ROWS > 0 && this.rows.length > MAX_ROWS) this.rows.shift();

			this.parseBuffer = this.parseBuffer.slice(PACKET_SIZE);
		}
	}

	getRows(fromIndex = 0) {
		const safe = Math.max(0, Number(fromIndex) || 0);
		return {
			rows: this.rows.slice(safe),
			nextIndex: this.rows.length,
			total: this.rows.length,
		};
	}

	status() {
		return {
			connected: !!this.port?.isOpen,
			port: this.connectedPort,
			baudRate: this.baudRate,
			parseBufferBytes: this.parseBuffer.length,
			total: this.rows.length,
		};
	}
}

function parseIncoming(buf) {
	return {
		t: buf.readUInt32LE(1) / 100000,
		pos: buf.readInt32LE(5) - Math.pow(2, 31),
		err: buf.readInt16LE(9),
		cur: buf.readInt16LE(11),
		vel: buf.readInt16LE(13),
		busV: buf.readInt16LE(15),
		pwm: buf.readInt16LE(17),
		pid_p: buf.readInt16LE(19),
		pid_i: buf.readInt16LE(21),
		pid_d: buf.readInt16LE(23),
		com_pos: buf.readInt32LE(25),
	};
}

function json(res, status, payload) {
	res.writeHead(status, { "Content-Type": "application/json; charset=utf-8" });
	res.end(JSON.stringify(payload));
}

function text(res, status, payload) {
	res.writeHead(status, { "Content-Type": "text/plain; charset=utf-8" });
	res.end(payload);
}

function readBody(req) {
	return new Promise((resolve, reject) => {
		let body = "";
		req.on("data", chunk => {
			body += chunk;
			if (body.length > 1_000_000) reject(new Error("Body too large"));
		});
		req.on("end", () => resolve(body));
		req.on("error", reject);
	});
}

const html = String.raw`<!doctype html>
<html lang="en">
<head>
	<meta charset="UTF-8" />
	<meta name="viewport" content="width=device-width, initial-scale=1.0" />
	<title>V2 - Serial Reader Architecture</title>
	<link rel="stylesheet" href="/assets/uplot.min.css" />
	<script src="/assets/uplot.iife.min.js"></script>
	<script src="/assets/html2canvas.min.js"></script>
	<style>
		:root { --bg: #0d1117; --card: #161b22; --border: #30363d; --accent: #238636; --red: #da3633; }
		body { background: var(--bg); color: #c9d1d9; font-family: Segoe UI, Arial, sans-serif; margin: 0; display: flex; height: 100vh; overflow: hidden; }
		.sidebar { width: 360px; background: var(--card); border-right: 1px solid var(--border); display: flex; flex-direction: column; padding: 12px; overflow-y: auto; gap: 12px; }
		.section-title { font-size: 11px; font-weight: bold; color: #8b949e; border-bottom: 1px solid var(--border); padding-bottom: 3px; text-transform: uppercase; }
		.hud-row { display: flex; justify-content: space-between; background: #000; padding: 8px; border-radius: 4px; border: 1px solid #30363d; font-family: monospace; font-size: 13px; color: #58a6ff; }
		.param-grid { display: flex; flex-direction: column; gap: 3px; max-height: 430px; overflow-y: auto; padding-right: 5px; }
		.param-row { display: grid; grid-template-columns: 150px 1fr; gap: 5px; align-items: center; font-size: 11px; }
		.param-row input, select { background: #0d1117; border: 1px solid var(--border); color: #7ee787; padding: 6px; text-align: center; border-radius: 3px; }
		.btn { border: none; padding: 10px; border-radius: 4px; cursor: pointer; font-weight: bold; color: white; font-size: 12px; transition: transform 0.12s ease, box-shadow 0.18s ease, filter 0.18s ease; }
		.btn:hover { filter: brightness(1.08); transform: translateY(-1px); box-shadow: 0 6px 14px rgba(0, 0, 0, 0.28); }
		.btn:active { transform: translateY(1px) scale(0.98); filter: brightness(0.95); box-shadow: 0 2px 6px rgba(0, 0, 0, 0.25); }
		.btn-run { background: var(--accent); width: 100%; }
		.btn-stop { background: var(--red); width: 100%; }
		.btn-pause { background: #f39c12; }
		.btn-pause.active { background: #1f6feb; }
		.btn-repeat { background: #8e44ad; }
		.btn-clear { background: #ef4444; width: 100%; }
		.btn-util { background: #30363d; }
		.status { font-size: 12px; color: #8b949e; background: #11161d; border: 1px solid var(--border); padding: 7px; border-radius: 4px; }
		.main-content { flex: 1; display: grid; grid-template-columns: 1fr 1fr; grid-template-rows: repeat(3, 1fr); padding: 8px; gap: 8px; }
		.chart-wrapper { background: var(--card); border: 1px solid var(--border); border-radius: 4px; position: relative; }
		.u-legend { font-size: 11px !important; font-weight: bold; padding: 0 !important; margin-left: 50px !important; }
		.u-legend th { color: #8b949e !important; }
		.u-legend { white-space: nowrap !important; }
		.uplot .u-axis { color: #8b949e !important; }
		.uplot .u-label { color: #c9d1d9 !important; }
	</style>
</head>
<body>

<div class="sidebar">
	<div class="section-title">Connection</div>
	<div style="display:flex; gap:5px;">
		<select id="ports" style="flex:0 1 58%; min-width:0;"></select>
		<button class="btn btn-util" id="scanBtn" style="padding:5px 10px;">SCAN</button>
		<button class="btn btn-util" id="connBtn" style="padding:5px 10px; min-width:110px; white-space:nowrap;">CONNECT</button>
	</div>
	<div class="status" id="status">Disconnected</div>

	<div class="section-title">Status Metrics</div>
	<div class="hud-row">
		<div>P: <span id="h-pos">0</span></div>
		<div>E: <span id="h-err">0</span></div>
		<div>C: <span id="h-cur">0</span></div>
	</div>

	<div class="section-title">Parameters</div>
	<div class="param-grid" id="param-list"></div>

	<button class="btn btn-run" id="runBtn">RUN COMMAND</button>
	<button class="btn btn-stop" id="stopBtn">STOP (RESET)</button>

	<div style="display:grid; grid-template-columns: 1fr 1fr; gap:8px;">
		<button class="btn btn-repeat" id="repeatBtn">REPEAT</button>
		<button class="btn btn-pause" id="pauseBtn">PAUSE</button>
	</div>

	<button class="btn btn-clear" id="clearBtn">CLEAR</button>

	<div style="display:grid; grid-template-columns: 1fr 1fr; gap:8px;">
		<button class="btn btn-util" id="csvBtn">EXPORT CSV</button>
		<button class="btn btn-util" id="imgBtn">SAVE IMAGE</button>
	</div>

	<div class="section-title">Bus Voltage</div>
	<div id="bus-graph" style="height:300px; background:#000; border-radius:4px;"></div>
</div>

<div class="main-content" id="capture-area">
	<div class="chart-wrapper" id="c-pos"></div>
	<div class="chart-wrapper" id="c-cur"></div>
	<div class="chart-wrapper" id="c-err"></div>
	<div class="chart-wrapper" id="c-pid"></div>
	<div class="chart-wrapper" id="c-vel"></div>
	<div class="chart-wrapper" id="c-pwm"></div>
</div>

<script>
	const labels = ${JSON.stringify(LABELS)};
	const defs = ${JSON.stringify(DEFS)};
	let isPaused = false;
	let isConnected = false;
	let pollTimer = null;
	let lastIndex = 0;
	let dataLog = [];
	let streams = makeEmptyStreams();

	const statusEl = document.getElementById("status");
	const portsEl = document.getElementById("ports");
	const connBtn = document.getElementById("connBtn");

	function makeEmptyStreams() {
		return { t:[], pos:[], cpos:[], cur:[], cur_f:[], err:[], p:[], i:[], d:[], vel:[], bus:[], pwm:[] };
	}

	async function api(url, options) {
		const response = await fetch(url, options);
		if (!response.ok) {
			const text = await response.text();
			throw new Error(text || ("HTTP " + response.status));
		}
		return response.json();
	}

	const paramContainer = document.getElementById("param-list");
	labels.forEach((l, i) => {
		paramContainer.innerHTML += "<div class=\"param-row\"><span>" + l + "</span><input type=\"number\" id=\"p-" + i + "\" value=\"" + defs[i] + "\"></div>";
	});

	function createChart(id, title, seriesConfigs, customDim) {
		const w = customDim ? customDim.w : (window.innerWidth - 380) / 2;
		const h = customDim ? customDim.h : (window.innerHeight / 3) - 70;
		const opts = {
			width: w, height: h, title: title,
			scales: { x: { time: false } },
			series: [{}, ...seriesConfigs],
			axes: [
				{
					scale: "x",
					stroke: "#8b949e",
					grid: { stroke: "#21262d" },
					size: 30,
				},
				{
					scale: "y",
					stroke: "#8b949e",
					grid: { stroke: "#21262d" },
					size: 56,
				},
			],
			cursor: { focus: { prox: 16 } },
			legend: { show: true, live: false }
		};
		return new uPlot(opts, [[], ...seriesConfigs.map(() => [])], document.getElementById(id));
	}

	const charts = {
		pos: createChart("c-pos", "Position", [
			{ label: "Pos", stroke: "#58a6ff", width: 2 },
			{ label: "Com Pos", stroke: "#8b949e", width: 1, dash: [5, 5] }
		]),
		cur: createChart("c-cur", "Current", [
			{ label: "I", stroke: "#7ee787", width: 2 },
			{ label: "Ifilt (LPF)", stroke: "#d2a8ff", width: 2, dash: [6, 4] }
		]),
		err: createChart("c-err", "Pos Error", [
			{ label: "Error", stroke: "#f85149", width: 2 }
		]),
		pid: createChart("c-pid", "P I D Components", [
			{ label: "P", stroke: "#ff7b72", width: 1.5 },
			{ label: "I", stroke: "#7ee787", width: 1.5 },
			{ label: "D", stroke: "#58a6ff", width: 1.5 }
		]),
		vel: createChart("c-vel", "Velocity", [
			{ label: "V", stroke: "#e3b341", width: 2 }
		]),
		pwm: createChart("c-pwm", "PWM Duty", [
			{ label: "PWM", stroke: "#ffa657", width: 2 }
		]),
		bus: createChart("bus-graph", "", [
			{ label: "Bus V", stroke: "#8b949e", width: 2 }
		], {w: 335, h: 280})
	};

	function applyRows(rows) {
		for (const r of rows) {
			streams.t.push(r[0]);
			streams.pos.push(r[1]);
			streams.cpos.push(r[2]);
			streams.cur.push(r[3]);
			streams.cur_f.push(r[4]);
			streams.err.push(r[5]);
			streams.p.push(r[6]);
			streams.i.push(r[7]);
			streams.d.push(r[8]);
			streams.vel.push(r[9]);
			streams.bus.push(r[10]);
			streams.pwm.push(r[11]);
			dataLog.push(r);
		}

		// Keep full history in memory until CLEAR is pressed.

		if (!isPaused) {
			charts.pos.setData([streams.t, streams.pos, streams.cpos]);
			charts.cur.setData([streams.t, streams.cur, streams.cur_f]);
			charts.err.setData([streams.t, streams.err]);
			charts.pid.setData([streams.t, streams.p, streams.i, streams.d]);
			charts.vel.setData([streams.t, streams.vel]);
			charts.pwm.setData([streams.t, streams.pwm]);
			charts.bus.setData([streams.t, streams.bus]);
			if (rows.length) {
				const d = rows[rows.length - 1];
				document.getElementById("h-pos").innerText = d[1];
				document.getElementById("h-err").innerText = d[5];
				document.getElementById("h-cur").innerText = d[3];
			}
		}
	}

	async function refreshPorts() {
		const data = await api("/ports");
		portsEl.innerHTML = "";
		data.ports.forEach(p => {
			const o = document.createElement("option");
			o.value = p.path;
			o.textContent = p.label;
			portsEl.appendChild(o);
		});
		if (!data.ports.length) {
			const o = document.createElement("option");
			o.value = "";
			o.textContent = "No serial ports";
			portsEl.appendChild(o);
		}
	}

	async function connectOrDisconnect() {
		if (!isConnected) {
			const selected = portsEl.value;
			if (!selected) return;
			const data = await api("/connect", {
				method: "POST",
				headers: { "Content-Type": "application/json" },
				body: JSON.stringify({ path: selected })
			});
			isConnected = true;
			connBtn.textContent = "DISCONNECT";
			statusEl.textContent = "Connected: " + data.port + " @ " + data.baudRate;
			startPolling();
			return;
		}

		await api("/disconnect", { method: "POST" });
		isConnected = false;
		connBtn.textContent = "CONNECT";
		statusEl.textContent = "Disconnected";
		stopPolling();
	}

	function startPolling() {
		if (pollTimer) return;
		pollTimer = setInterval(async () => {
			try {
				const data = await api("/data?from=" + lastIndex);
				if (data.rows.length) {
					applyRows(data.rows);
					lastIndex = data.nextIndex;
				}
				statusEl.textContent = (data.connected ? "Connected" : "Disconnected") +
					" | rows: " + data.total +
					" | parse: " + data.parseBufferBytes + "B";
			} catch (err) {
				statusEl.textContent = "Polling error: " + err.message;
			}
		}, 40);
	}

	function stopPolling() {
		if (!pollTimer) return;
		clearInterval(pollTimer);
		pollTimer = null;
	}

	async function clearAllData() {
		await api("/clear", { method: "POST" });
		lastIndex = 0;
		dataLog = [];
		streams = makeEmptyStreams();
		charts.pos.setData([[], [], []]);
		charts.cur.setData([[], [], []]);
		charts.err.setData([[], []]);
		charts.pid.setData([[], [], [], []]);
		charts.vel.setData([[], []]);
		charts.pwm.setData([[], []]);
		charts.bus.setData([[], []]);
		document.getElementById("h-pos").innerText = "0";
		document.getElementById("h-err").innerText = "0";
		document.getElementById("h-cur").innerText = "0";
		statusEl.textContent = "All data cleared";
	}

	async function sendRaw(v) {
		await api("/send-raw", {
			method: "POST",
			headers: { "Content-Type": "application/json" },
			body: JSON.stringify({ value: v })
		});
	}

	async function sendRun() {
		const cmd = new Int32Array(18);
		cmd[0] = 200;
		for (let i = 1; i <= 13; i++) cmd[i] = parseInt(document.getElementById("p-" + i).value, 10) || 0;
		const faul = parseInt(document.getElementById("p-0").value, 10) || 0;
		const zero = parseInt(document.getElementById("p-14").value, 10) || 0;
		const hold = parseInt(document.getElementById("p-15").value, 10) || 0;
		cmd[14] = faul + (2 * zero) + (4 * hold);
		cmd[15] = 54;
		cmd[17] = 201;

		let sum = 0;
		for (let i = 0; i <= 15; i++) {
			const val = Math.abs(cmd[i]);
			const f1 = Math.floor(val / 65536);
			sum += f1 + (val - f1 * 65536);
		}
		cmd[16] = sum;

		await api("/send-cmd", {
			method: "POST",
			headers: { "Content-Type": "application/json" },
			body: JSON.stringify({ cmdArray: Array.from(cmd) })
		});
	}

	function togglePause() {
		isPaused = !isPaused;
		const btn = document.getElementById("pauseBtn");
		btn.classList.toggle("active", isPaused);
		btn.innerText = isPaused ? "RESME" : "PAUSE";
	}

	function downloadCSV() {
		const csv = "Time,Pos,ComPos,Cur,Ifilt,Err,PidP,PidI,PidD,Vel,BusV,PWM\n" + dataLog.map(r => r.join(",")).join("\n");
		const a = document.createElement("a");
		a.href = URL.createObjectURL(new Blob([csv], {type:"text/csv"}));
		a.download = "vibe_data.csv";
		a.click();
	}

	function screenshot() {
		html2canvas(document.body).then(canvas => {
			const a = document.createElement("a");
			a.href = canvas.toDataURL();
			a.download = "capture.png";
			a.click();
		});
	}

	document.getElementById("scanBtn").addEventListener("click", () => refreshPorts().catch(e => statusEl.textContent = e.message));
	connBtn.addEventListener("click", () => connectOrDisconnect().catch(e => statusEl.textContent = e.message));
	document.getElementById("runBtn").addEventListener("click", () => sendRun().catch(e => statusEl.textContent = e.message));
	document.getElementById("repeatBtn").addEventListener("click", () => sendRun().catch(e => statusEl.textContent = e.message));
	document.getElementById("stopBtn").addEventListener("click", () => sendRaw(255).catch(e => statusEl.textContent = e.message));
	document.getElementById("pauseBtn").addEventListener("click", togglePause);
	document.getElementById("clearBtn").addEventListener("click", () => clearAllData().catch(e => statusEl.textContent = e.message));
	document.getElementById("csvBtn").addEventListener("click", downloadCSV);
	document.getElementById("imgBtn").addEventListener("click", screenshot);

	window.addEventListener("resize", () => location.reload());
	refreshPorts().catch(e => { statusEl.textContent = "Init error: " + e.message; });
</script>
</body>
</html>`;

const service = new V2SerialService();

const server = http.createServer(async (req, res) => {
	try {
		if (req.method === "GET" && LOCAL_ASSETS[req.url]) {
			const asset = LOCAL_ASSETS[req.url];
			if (!fs.existsSync(asset.filePath)) {
				text(res, 500, "Missing local asset: " + asset.filePath);
				return;
			}
			res.writeHead(200, {
				"Content-Type": asset.contentType,
				"Cache-Control": "public, max-age=31536000",
			});
			fs.createReadStream(asset.filePath).pipe(res);
			return;
		}

		if (req.method === "GET" && req.url === "/") {
			res.writeHead(200, { "Content-Type": "text/html; charset=utf-8" });
			res.end(html);
			return;
		}

		if (req.method === "GET" && req.url === "/ports") {
			const ports = await service.listPorts();
			json(res, 200, { ports: ports });
			return;
		}

		if (req.method === "GET" && req.url.startsWith("/data")) {
			const url = new URL(req.url, "http://localhost");
			const from = Number(url.searchParams.get("from") || 0);
			const chunk = service.getRows(from);
			json(res, 200, {
				rows: chunk.rows,
				nextIndex: chunk.nextIndex,
				total: chunk.total,
				parseBufferBytes: service.status().parseBufferBytes,
				connected: service.status().connected,
			});
			return;
		}

		if (req.method === "GET" && req.url === "/health") {
			json(res, 200, { ok: true });
			return;
		}

		if (req.method === "POST" && req.url === "/connect") {
			const raw = await readBody(req);
			const payload = raw ? JSON.parse(raw) : {};
			await service.connect(String(payload.path || "").trim(), Number(payload.baudRate || DEFAULT_BAUD_RATE));
			json(res, 200, { connected: true, port: service.status().port, baudRate: service.status().baudRate });
			return;
		}

		if (req.method === "POST" && req.url === "/disconnect") {
			await service.disconnect();
			json(res, 200, { connected: false });
			return;
		}

		if (req.method === "POST" && req.url === "/send-cmd") {
			const raw = await readBody(req);
			const payload = raw ? JSON.parse(raw) : {};
			const ok = service.sendCmd(Array.isArray(payload.cmdArray) ? payload.cmdArray : []);
			if (!ok) {
				json(res, 409, { error: "Serial port not connected" });
				return;
			}
			json(res, 200, { ok: true });
			return;
		}

		if (req.method === "POST" && req.url === "/send-raw") {
			const raw = await readBody(req);
			const payload = raw ? JSON.parse(raw) : {};
			const ok = service.sendRaw(Number(payload.value));
			if (!ok) {
				json(res, 409, { error: "Serial port not connected" });
				return;
			}
			json(res, 200, { ok: true });
			return;
		}

		if (req.method === "POST" && req.url === "/clear") {
			service.clearAllData();
			json(res, 200, { cleared: true });
			return;
		}

		text(res, 404, "Not Found");
	} catch (err) {
		text(res, 500, err && err.message ? err.message : "Internal Server Error");
	}
});

server.listen(DEFAULT_HTTP_PORT, () => {
	console.log("GUI ready at http://localhost:" + DEFAULT_HTTP_PORT);
});
