const {defineConfig} = require("@playwright/test");
module.exports = defineConfig({
  workers:1, retries:0, reporter:"list",
  use:{baseURL:"http://127.0.0.1:8001", screenshot:"off", trace:"off"},
  webServer:{
    command:"cd .. && python -m qa.serve",
    url:"http://127.0.0.1:8001/readyz", reuseExistingServer:false
  },
  projects:["chromium","firefox"].flatMap(browserName =>
    [390,1280].map(width => ({
      name:(browserName === "chromium" ? "chrome" : browserName)+"-"+width,
      use:{browserName, ...(browserName === "chromium" ? {channel:"chrome"} : {}),
        viewport:{width,height:844}}
    })))
});
