// Screenshots of every tab in demo mode, desktop and phone width.
//   npm run shots -- <output dir>
// Starts its own vite dev server, drives the in-browser demo car (no car needed) and uses the
// system Chrome (set CHROME_PATH to override), so nothing is downloaded.

import { existsSync, mkdirSync } from "node:fs";
import { join, resolve } from "node:path";
import { chromium } from "playwright-core";
import { createServer } from "vite";

const out = resolve(process.argv[2] ?? "shots");
mkdirSync(out, { recursive: true });

const CHROME =
  process.env.CHROME_PATH ??
  ["/Applications/Google Chrome.app/Contents/MacOS/Google Chrome", "/usr/bin/google-chrome", "/usr/bin/chromium"].find(existsSync);
if (!CHROME) throw new Error("No Chrome found. Set CHROME_PATH.");

const server = await createServer({ server: { port: 5199, strictPort: true, proxy: {} }, logLevel: "error" });
await server.listen();
const base = "http://localhost:5199/";
const browser = await chromium.launch({ executablePath: CHROME, headless: true });
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const written = [];

async function open(size, tab, state, extra = "") {
  const ctx = await browser.newContext({ viewport: size, colorScheme: "dark", deviceScaleFactor: 1 });
  await ctx.addInitScript((t) => {
    try {
      localStorage.setItem("racer-tab", t);
    } catch {}
  }, tab);
  const page = await ctx.newPage();
  await page.goto(`${base}?demo=1&state=${state}${extra}`);
  return { ctx, page };
}

async function shot(page, name, fullPage = false) {
  const file = join(out, `${name}.png`);
  await page.screenshot({ path: file, fullPage });
  written.push(file);
}

const DESKTOP = { width: 1280, height: 860 };
const PHONE = { width: 390, height: 844 };

const click = (page, name, opts = {}) => page.getByRole("button", { name, ...opts }).first().click({ timeout: 5000 });
const section = (page, name) => page.getByRole("group", { name: "System sections" }).getByRole("button", { name }).click({ timeout: 5000 });

/** Each job gets its own browser context; up to POOL of them run at once. */
const jobs = [];
const job = (name, size, tab, state, run, extra = "") => jobs.push({ name, size, tab, state, run, extra });

for (const [size, prefix, full] of [
  [DESKTOP, "", false],
  [PHONE, "phone-", true],
]) {
  // every tab on a driving car
  for (const tab of ["drive", "live", "tune", "data", "system"]) {
    job(`${prefix}${tab}`, size, tab, "driving", async (page) => {
      await sleep(3000);
      await shot(page, `${prefix}${tab}`, full);
      // what a phone or laptop shows without scrolling
      if (tab === "drive" && full) await shot(page, `${prefix}${tab}-fold`);
    });
  }
  job(`${prefix}idle`, size, "drive", "idle", async (page) => {
    await sleep(1200);
    await shot(page, `${prefix}drive-idle`, full);
    await click(page, "Start car", { exact: true });
    await sleep(2200);
    await shot(page, `${prefix}drive-starting`);
    await sleep(5000);
    await shot(page, `${prefix}drive-ready`, full);
    await click(page, /^Gap follow/);
    await sleep(400);
    await shot(page, `${prefix}drive-gap-starting`);
    await sleep(2500);
    await shot(page, `${prefix}drive-gap-running`);
    await page.keyboard.press("Escape");
    await sleep(200);
    await shot(page, `${prefix}drive-stop-sending`);
    await sleep(2000);
    await shot(page, `${prefix}drive-stopped`);
  });
}

job("health", DESKTOP, "system", "running", async (page) => {
  await sleep(2000);
  for (const name of ["Services", "Logs", "Health"]) {
    await section(page, name);
    await sleep(500);
    await shot(page, `system-${name.toLowerCase()}`, true);
  }
});

// a failed start: the reason under the button, and a status chip from another tab
job("failed", DESKTOP, "drive", "idle", async (page) => {
  await sleep(900);
  await click(page, "Fail next start");
  await click(page, "Start car", { exact: true });
  await sleep(2600);
  await shot(page, "drive-start-failed");
  await click(page, "Start car", { exact: true });
  await page.keyboard.press("Control+2");
  await sleep(900);
  await shot(page, "live-while-starting");
}, "&panel=1");

// warn, do not block: a low battery still starts a drive
for (const [size, prefix] of [
  [DESKTOP, ""],
  [PHONE, "phone-"],
]) {
  job(`${prefix}lowbatt`, size, "drive", "running", async (page) => {
    await sleep(1200);
    await click(page, "Demo");
    await click(page, /Battery: ok/);
    await click(page, "Hide demo controls");
    await sleep(2500);
    await shot(page, `${prefix}drive-low-battery`, !!prefix);
    await click(page, /^Gap follow/);
    await sleep(2500);
    await shot(page, `${prefix}drive-low-battery-running`);
  });
}

job("reconnecting", DESKTOP, "drive", "driving", async (page) => {
  await sleep(2500);
  await click(page, "Drop link 10 s");
  await sleep(2000);
  await page.keyboard.press("Escape");
  await sleep(7000);
  await shot(page, "reconnecting");
}, "&panel=1");

job("data-delete", DESKTOP, "data", "running", async (page) => {
  await sleep(1500);
  await click(page, /^Delete 2026-11-11/);
  await sleep(200);
  await shot(page, "data-delete-confirm");
});

const POOL = 5;
const failed = [];
await Promise.all(
  Array.from({ length: POOL }, async () => {
    for (let j = jobs.shift(); j; j = jobs.shift()) {
      const { ctx, page } = await open(j.size, j.tab, j.state, j.extra);
      try {
        await j.run(page);
      } catch (e) {
        failed.push(`${j.name}: ${String(e).split("\n")[0]}`);
      }
      await ctx.close();
    }
  }),
);

await browser.close();
await server.close();
console.log(written.join("\n"));
if (failed.length) {
  console.error(`failed:\n${failed.join("\n")}`);
  process.exitCode = 1;
}
