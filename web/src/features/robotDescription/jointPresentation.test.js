import {jointRange,jointPositionText,localHome} from "./jointPresentation";
it("uses model limits for a bounded local reset",()=>{
 const j={jointType:"prismatic",limit:{lower:0.02,upper:0.42}};
 expect(jointRange(j)).toEqual({lower:0.02,upper:0.42}); expect(localHome(j)).toBe(0.02);
 expect(jointRange({jointType:"prismatic",limit:{lower:1,upper:0}})).toBeNull();
});
it("distinguishes linear units, angular units and missing measurements",()=>{
 expect(jointPositionText("prismatic",0.175)).toBe("0.175 m (175.0 mm)");
 expect(jointPositionText("revolute",1)).toContain("rad");
 expect(jointPositionText("prismatic",undefined)).toBe("Unknown");
 expect(jointPositionText("prismatic",Infinity)).toBe("Unknown");
});
