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
  await expect(page.getByRole("status")).toHaveText("Record archived.");
  await page.getByText("Load audit events").click();
  await expect(page.locator("#events")).toContainText("archive");
  expect(await page.evaluate(()=>localStorage.length + sessionStorage.length)).toBe(0);
  await page.getByText("Sign out").click();
  await expect(input).toBeFocused();
  await enter(keys.Beta);
  await expect(page.getByText("No records yet.")).toBeVisible();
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
