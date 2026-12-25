const {test,expect} = require("@playwright/test");
const {readFileSync} = require("node:fs");
const {pathToFileURL} = require("node:url");
const {resolve} = require("node:path");

async function audit(page) {
  const violations = await page.evaluate(async () => {
    const result = await window.axe.run(document, {runOnly:["wcag2a","wcag2aa","wcag21aa"]});
    return result.violations.map(v => [v.id,v.nodes.map(n=>[n.target,n.failureSummary])]);
  });
  expect(violations).toEqual([]);
  expect(await page.evaluate(()=> document.documentElement.scrollWidth <= innerWidth)).toBe(true);
}

test.beforeEach(async ({page}) => {
  await page.addInitScript({path:require.resolve("axe-core/axe.min.js")});
});

test("keyboard, empty state, scoped changes and sign-out",async ({page}, info) => {
  const keys = JSON.parse(readFileSync(process.env.P13_FIXTURE,"utf8"));
  const label = "Example " + info.project.name;
  const input = page.getByLabel("Member credential");
  async function enter(key) {
    await input.fill(key);
    await input.press("Enter");
  }
  await page.goto("/");
  await page.keyboard.press("Tab");
  await expect(input).toBeFocused();
  await audit(page);
  await enter("invalid");
  await expect(page.getByRole("status")).toContainText("invalid");
  await enter(keys.Alpha);
  await expect(page.locator("#listHeading")).toBeFocused();
  await page.getByLabel("Record title").fill(label);
  const result = page.waitForResponse(r => r.request().method() === "POST" && r.url().endsWith("/v1/records"));
  await page.getByText("Create draft").click();
  expect((await result).status()).toBe(201);
  await expect(page.getByRole("status")).toHaveText("Draft created.");
  await page.getByRole("button",{name:label,exact:true}).click();
  await expect(page.locator("#name")).toBeFocused();
  await audit(page);
  await page.getByText("Archive record").click();
  await expect(page.getByRole("dialog")).toContainText(label);
  await expect(page.getByRole("button",{name:"Cancel"})).toBeFocused();
  await page.keyboard.press("Escape");
  await expect(page.getByRole("dialog")).toBeHidden();
  await page.getByText("Archive record").click();
  await page.getByText("Confirm archive").click();
  await expect(page.getByRole("status")).toHaveText("Record archived.");
  await page.getByLabel("Search titles").fill(label.toUpperCase());
  await page.getByRole("combobox",{name:"State",exact:true}).selectOption("draft");
  await page.getByText("Apply filters").click();
  await expect(page.locator("#records")).toContainText("No matches");
  await page.getByRole("combobox",{name:"State",exact:true}).selectOption("archived");
  await page.getByText("Apply filters").click();
  await expect(page.locator("#matches")).toHaveText("Showing 1 to 1 of 1");
  await expect(page.locator("#records")).toContainText(label);
  await page.getByText("Load audit events").click();
  await expect(page.locator("#events")).toContainText("archive");
  expect(await page.evaluate(()=>localStorage.length + sessionStorage.length)).toBe(0);
  await page.getByText("Sign out").click();
  await expect(input).toBeFocused();
  await enter(keys.Beta);
  await expect(page.getByText("No records yet.")).toBeVisible();
  await expect(page.locator("#total")).toHaveText("0");
  await expect(page.getByLabel("Search titles")).toHaveValue("");
  await expect(page.locator("#create")).toBeHidden();
  await expect(page.locator("#history")).toBeHidden();
  await expect(page.locator("body")).not.toContainText(label);
  await page.reload();
  await expect(input).toHaveValue("");
});

test("archive keyboard and contrast",async ({page}) => {
  await page.goto(pathToFileURL(resolve("../web/replay.html")).href);
  await page.keyboard.press("Tab");
  await expect(page.locator(".skip-link")).toBeFocused();
  await page.locator("#demo").click();
  await expect(page.locator("#rows tr").first()).toBeVisible();
  await audit(page);
  await page.locator("#theme").click();
  await audit(page);
  await page.locator("#clear").click();
  await expect(page.locator("#empty")).toBeVisible();
});

test("idle timeout clears the dashboard and permits an extension",async ({page}) => {
  const keys = JSON.parse(readFileSync(process.env.P13_FIXTURE,"utf8"));
  await page.clock.install();
  await page.goto("/");
  const input = page.getByLabel("Member credential");
  await input.fill(keys.Beta);
  await input.press("Enter");
  await expect(page.locator("#listHeading")).toBeFocused();
  await page.clock.fastForward(14 * 60 * 1000 + 1000);
  await expect(page.locator("#warning")).toBeVisible();
  await page.getByRole("button",{name:"Stay signed in"}).click();
  await expect(page.locator("#warning")).toBeHidden();
  await page.clock.fastForward(2 * 60 * 1000);
  await expect(page.locator("#desk")).toBeVisible();
  await page.clock.fastForward(14 * 60 * 1000);
  await expect(input).toBeFocused();
  await expect(page.getByRole("status")).toContainText("inactivity");
  await expect(page.locator("#total")).toBeEmpty();
  await expect(page.locator("#access")).toBeEmpty();
});

test("PX4 and ArduPilot comparison stays local and clears both sources",async ({page})=>{
  const {ulog,dataflash}=require("../tests/controller-fixtures.cjs");
  const external=[];
  page.on("request",r=>{ if (!r.url().startsWith("file:")) external.push(r.url()); });
  await page.goto(pathToFileURL(resolve("../web/replay.html")).href);
  const open=(name,buffer)=>page.locator("#file").setInputFiles({name,mimeType:"application/octet-stream",buffer});
  await open("small.ulg",ulog());
  await expect(page.locator("#source")).toHaveText("PX4");
  await page.locator("#pin").click();
  await open("sample.BIN",dataflash());
  await expect(page.locator("#legend")).toContainText("Active / ArduPilot");
  await expect(page.locator("#legend")).toContainText("Reference / PX4");
  await expect(page.locator("#plots polyline")).toHaveCount(4);
  await page.getByRole("button",{name:"Inspect sample 2"}).click();
  await expect(page.locator("#detail-alt")).toHaveText("44.6");
  await expect(page.locator("#detail-phase")).toHaveText("Fix 3");
  await audit(page);
  await open("invalid.ulg",Buffer.from("bad"));
  await expect(page.locator("#quality")).toHaveText("Rejected");
  await expect(page.locator("#rows tr")).toHaveCount(0);
  await expect(page.locator("#legend")).toContainText("Reference / PX4");
  await page.locator("#clear").click();
  await expect(page.locator("#plots")).toBeHidden();
  await expect(page.locator("#legend")).toBeEmpty();
  await expect(page.locator("#plots polyline")).toHaveCount(0);
  await page.locator("#examples").click();
  await expect(page.locator("#quality")).toHaveText("Synthetic");
  await expect(page.locator("#legend")).toContainText("PX4 example");
  await expect(page.locator("#legend")).toContainText("ArduPilot example");
  await expect(page.locator("#plots polyline")).toHaveCount(4);
  await page.locator("#next").click();
  await expect(page.locator("#rows tr")).toHaveCount(11);
  await page.locator("#unpin").click();
  await expect(page.locator("#plots polyline")).toHaveCount(2);
  expect(external).toEqual([]);
});
