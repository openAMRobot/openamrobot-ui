import {act,renderHook} from "@testing-library/react";
import useRobotDescriptionTopic from "./useRobotDescriptionTopic";
it("drops old descriptions and callbacks on source change and reconnect",()=>{
 const topics=[];window.ROSLIB={Topic:jest.fn().mockImplementation(()=>{const t={subscribe:cb=>{t.receive=cb;},unsubscribe:jest.fn()};topics.push(t);return t;})};
 const events={};const ros={on:(event,cb)=>{events[event]=cb;},removeListener:jest.fn()};
 const {result,rerender,unmount}=renderHook(useRobotDescriptionTopic,{initialProps:{ros}});
 act(()=>topics[0].receive({data:"old"}));expect(result.current).toBe("old");
 act(()=>events.close());expect(result.current).toBeNull();
 act(()=>topics[0].receive({data:"late"}));expect(result.current).toBeNull();
 act(()=>events.connection());act(()=>topics[1].receive({data:"new"}));expect(result.current).toBe("new");
 rerender({ros:{}});expect(result.current).toBeNull();unmount();delete window.ROSLIB;
});
