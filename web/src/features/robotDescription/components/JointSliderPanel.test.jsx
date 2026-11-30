import React from "react";
import {render,screen,fireEvent} from "@testing-library/react";
import "@testing-library/jest-dom";
import JointSliderPanel from "./JointSliderPanel";
const robot={joints:{lift:{name:"lift",jointType:"prismatic",limit:{lower:0.02,upper:0.42}},arm:{name:"arm",jointType:"revolute",limit:{lower:-1,upper:1}}}};
it("uses prismatic model bounds and disables all live edits",()=>{
 const change=jest.fn(); const {rerender}=render(<JointSliderPanel robot={robot} jointValues={{lift:0.2}} onSetJointValue={change} mode="description"/>);
 const slider=screen.getByRole("slider",{name:"lift local visualization"});
 expect(slider).toHaveAttribute("min","0.02");expect(slider).toHaveAttribute("max","0.42");expect(screen.getByText("0.200 m (200.0 mm)")).toBeInTheDocument();
 fireEvent.change(slider,{target:{value:"0.3"}});expect(change).toHaveBeenCalledWith("lift",0.3);
 rerender(<JointSliderPanel robot={robot} jointValues={{}} onSetJointValue={change} mode="live"/>);
 expect(slider).toBeDisabled();expect(screen.getAllByText("Unknown")).toHaveLength(2);
});

it.each([4 * Math.PI, -4 * Math.PI])("does not warn about continuous wheel position %s outside the display window", (value) => {
 const continuous = {joints:{wheel:{name:"left_wheel_joint",jointType:"continuous"}}};
 render(<JointSliderPanel robot={continuous} jointValues={{left_wheel_joint:value}} mode="live"/>);
 expect(screen.getByText("continuous (display window)")).toBeInTheDocument();
 expect(screen.queryByText(/Reported value outside model limits/)).not.toBeInTheDocument();
 expect(screen.getByRole("slider",{name:"left_wheel_joint local visualization"})).toBeDisabled();
});

it("still warns when a bounded joint reports a position outside its URDF limits", () => {
 render(<JointSliderPanel robot={robot} jointValues={{lift:0.5,arm:2}} mode="live"/>);
 expect(screen.getAllByText(/Reported value outside model limits/)).toHaveLength(2);
});
