import {act,renderHook} from "@testing-library/react";
import useJointStates from "./useJointStates";
let topics;
beforeEach(()=>{jest.useFakeTimers();topics=[];window.ROSLIB={Topic:jest.fn().mockImplementation(()=>{const t={subscribe:jest.fn(cb=>{t.receive=cb;}),unsubscribe:jest.fn()};topics.push(t);return t;})};});
afterEach(()=>{jest.useRealTimers();delete window.ROSLIB;});
const initial={mode:"live",ros:{},jointNames:["lift_joint","arm"],homeValues:{lift_joint:0.02,arm:0}};
it("retains a recent position on effort-only input but still expires it",()=>{
 const {result}=renderHook(useJointStates,{initialProps:initial});
 act(()=>topics[0].receive({name:["lift_joint"],position:[0.2]}));
 act(()=>jest.advanceTimersByTime(100));
 act(()=>topics[0].receive({name:["lift_joint"],position:[],effort:[1]}));
 expect(result.current.values).toEqual({lift_joint:0.2});
 act(()=>jest.advanceTimersByTime(500));
 expect(result.current.values).toEqual({});
});
it("leaves missing, expired and invalid measurements unknown",()=>{
 const {result}=renderHook(useJointStates,{initialProps:initial}); expect(result.current.values).toEqual({});
 act(()=>topics[0].receive({name:["lift_joint"],position:[0.2]}));expect(result.current.values).toEqual({lift_joint:0.2});
 act(()=>jest.advanceTimersByTime(500));expect(result.current.values).toEqual({});
 act(()=>topics[0].receive({name:["arm"],position:[Infinity]}));expect(result.current.values).toEqual({});
});
it("clears source state, ignores late callbacks and cannot command live",()=>{
 const {result,rerender}=renderHook(useJointStates,{initialProps:initial});
 act(()=>topics[0].receive({name:["arm"],position:[1]}));rerender({...initial,ros:{}});
 act(()=>topics[0].receive({name:["arm"],position:[2]}));act(()=>result.current.setJointValue("arm",3));
 expect(result.current.values).toEqual({});expect(topics[0].unsubscribe).toHaveBeenCalled();
});
it("resets to a model-bounded local pose without ROS",()=>{
 const {result}=renderHook(useJointStates,{initialProps:{...initial,mode:"description"}});
 expect(result.current.values.lift_joint).toBe(0.02);act(()=>result.current.setJointValue("lift_joint",0.3));
 act(()=>result.current.resetJoints());expect(result.current.values.lift_joint).toBe(0.02);expect(window.ROSLIB.Topic).not.toHaveBeenCalled();
});
