import {validateModelResources,resourceStage} from "./modelResources";
it("rejects invalid descriptions and explicitly missing resource packages",()=>{
 expect(()=>validateModelResources("<robot",{})).toThrow("Invalid robot");
 expect(()=>validateModelResources('<robot><link><visual><geometry><mesh filename="package://openarm_description/meshes/a.stl"/></geometry></visual></link></robot>',{})).toThrow("openarm_description");
 expect(()=>validateModelResources('<robot><link><visual><geometry><mesh filename="package://openarm_description/meshes/a.stl"/></geometry></visual></link></robot>',{openarm_description:"/assets"})).not.toThrow();
 expect(resourceStage([{path:"missing.stl"}])).toBe("degraded"); expect(resourceStage([])).toBe("ready");
});
