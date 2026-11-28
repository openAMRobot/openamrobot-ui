// Synthetic URDF/resource browser controls, not accepted-model or robot evidence.
const path = require("path");
const {test,expect}=require("@playwright/test");
const visual=(pkg)=>`<visual><geometry><mesh filename="package://${pkg}/meshes/fixture.stl"/></geometry></visual>`;
const model=`<robot name="synthetic_combined">
<link name="base_footprint">${visual("openamrobot_description")}</link>
<link name="carriage">${visual("openamrobot_upperbody_description")}</link>
<link name="left_mount"/><link name="right_mount"/><link name="left_wrist">${visual("openarm_description")}</link><link name="right_wrist"/>
<joint name="lift_joint" type="prismatic"><parent link="base_footprint"/><child link="carriage"/><axis xyz="0 0 1"/><limit lower="0.02" upper="0.42" effort="1" velocity="1"/></joint>
<joint name="left_mount_joint" type="fixed"><parent link="carriage"/><child link="left_mount"/><origin xyz="0 0.2 0"/></joint>
<joint name="right_mount_joint" type="fixed"><parent link="carriage"/><child link="right_mount"/><origin xyz="0 -0.2 0"/></joint>
<joint name="openarm_left_joint1" type="revolute"><parent link="left_mount"/><child link="left_wrist"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
<joint name="openarm_right_joint1" type="revolute"><parent link="right_mount"/><child link="right_wrist"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>`;
const stl="solid fixture\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 0.1 0 0\nvertex 0 0.1 0\nendloop\nendfacet\nendsolid fixture";
const packageMap={openamrobot_description:"/fixture/platform",openamrobot_upperbody_description:"/fixture/upperbody",openarm_description:"/fixture/openarm"};
async function setup(page,missing=false){
 await page.addInitScript(()=>localStorage.setItem("openamrRuntimeConfig",JSON.stringify({demoMode:true})));
 await page.route("**/api/robot-description/manifest",r=>r.fulfill({json:{displayName:"Synthetic combined model",available:true,urdfUrl:"/fixture/model.urdf",packages:packageMap}}));
 await page.route("**/fixture/model.urdf",r=>r.fulfill({contentType:"application/xml",body:model}));
 const resources=[];
 await page.route("**/fixture/**/meshes/fixture.stl",r=>{resources.push(r.request().url());return r.fulfill(missing?{status:404,body:"missing fixture"}:{contentType:"model/stl",body:stl});});
 await page.goto("/robot");await page.getByRole("button",{name:"Skip",exact:true}).click();
 return resources;
}
test("existing viewer loads all package resources with URDF limits and local sliders",async({page},info)=>{
 const resources=await setup(page);
 await expect(page.getByText("Ready",{exact:true})).toBeVisible();
 const lift=page.getByRole("slider",{name:"lift_joint local visualization"});
 await expect(lift).toHaveAttribute("min","0.02");await expect(lift).toHaveAttribute("max","0.42");
 const currentValue=lift.locator("..").locator("div").first();
 await expect(currentValue.getByText("0.020 m (20.0 mm)",{exact:true})).toBeVisible();
 await lift.fill("0.22");await expect(currentValue.getByText("0.220 m (220.0 mm)",{exact:true})).toBeVisible();
 for(const dir of ["platform","upperbody","openarm"])expect(resources.some(url=>url.includes(`/fixture/${dir}/`))).toBeTruthy();
 await expect(page.locator("canvas").first()).toBeVisible();
 expect((await page.locator("canvas").first().boundingBox()).height).toBeGreaterThanOrEqual(400);
 await page.screenshot({path:info.outputPath("combined-model.png"),fullPage:true});
});
test("missing meshes stay explicit and never become Ready",async({page})=>{
 await setup(page,true);await expect(page.getByText("Resources missing",{exact:true})).toBeVisible();
 await expect(page.getByText(/failed to load/)).toBeVisible();
 await expect(page.getByText("Ready",{exact:true})).toHaveCount(0);
});
test("the existing URDFLoader keeps the right wrist unchanged when the left arm moves",async({page})=>{
 await page.route("**/model-test/URDFLoader.js",r=>r.fulfill({contentType:"text/javascript",path:path.join(__dirname,"../node_modules/urdf-loader/src/URDFLoader.js")}));
 await page.route("**/model-test/URDFClasses.js",r=>r.fulfill({contentType:"text/javascript",path:path.join(__dirname,"../node_modules/urdf-loader/src/URDFClasses.js")}));
 await page.route("**/model-test/three.module.js",r=>r.fulfill({contentType:"text/javascript",path:path.join(__dirname,"../node_modules/three/build/three.module.js")}));
 await page.route("**/model-test/loaders/*.js",r=>r.fulfill({contentType:"text/javascript",path:path.join(__dirname,"../node_modules/three/examples/jsm/loaders",path.basename(new URL(r.request().url()).pathname))}));
 await page.route("**/model-test/utils/*.js",r=>r.fulfill({contentType:"text/javascript",path:path.join(__dirname,"../node_modules/three/examples/jsm/utils",path.basename(new URL(r.request().url()).pathname))}));
 await page.goto("/robot");
 await page.addScriptTag({type:"importmap",content:JSON.stringify({imports:{three:"/model-test/three.module.js","three/examples/jsm/":"/model-test/"}})});
 const result=await page.evaluate(async(xml)=>{
  const {default:Loader}=await import("/model-test/URDFLoader.js");
  const robot=new Loader().parse(xml.replace(/<visual>[\s\S]*?<\/visual>/g,""));
  robot.updateMatrixWorld(true);
  const before=robot.links.right_wrist.matrixWorld.elements.slice();
  const leftBefore=robot.links.left_wrist.matrixWorld.elements.slice();
  robot.setJointValue("openarm_left_joint1",0.5);robot.updateMatrixWorld(true);
  return {before,after:robot.links.right_wrist.matrixWorld.elements.slice(),leftBefore,leftAfter:robot.links.left_wrist.matrixWorld.elements.slice()};
 },model);
 expect(result.after).toEqual(result.before);expect(result.leftAfter).not.toEqual(result.leftBefore);
});
