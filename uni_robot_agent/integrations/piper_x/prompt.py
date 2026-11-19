"""Robot context derives roles and sensors from the selected installation."""
from uni_robot_agent.context.prompt import Prompt, PromptContext, register_prompt_builder


@register_prompt_builder("piper_x")
def build(context: PromptContext) -> Prompt:
    episode = context.episode
    clean = context.tool_profile == "clean"
    pose_format = ("XYZ roll/pitch/yaw radians in state and move arguments" if clean else
                   "wxyz quaternions in state, and XYZ roll/pitch/yaw radians in move arguments")
    prompt = Prompt(user=context.task or (episode.instruction if episode else ""), system=(
        "You operate the physical robot identified in the environment description. "
        "Use its explicit arm roles and named wrist cameras; never infer a side from enumeration. "
        f"World poses refer to the registered grasp site in metres, {pose_format}. "
        "Do not substitute calibration or add TCP offsets. "
        "Inspect each motion result before dependent actions. Never replay a physical request identity or an uncertain action. "
        "An acknowledged reachable_prefix with confirmed idle feedback is normal bounded progress, "
        "not an emergency stop. Observe the new measured state and plan a new command toward the task goal; "
        "the same absolute goal may remain appropriate when only action_duration or travel_budget limited progress. "
        "Do not ask for operator recovery solely because a bounded path returned partial. "
        "Unknown execution, stale feedback, missing cameras, faults or a blocked control phase require recovery. "
        "Gripper closure does not prove a grasp. For handover, verify receiver retention before releasing the donor. "
        "Do not assume object or handover coordinates; use current observations. "
        "Finish records your completion claim; an external evaluator determines task success."
    ), sources=("integrations/piper_x/prompt.py",))
    if episode:
        environment = episode.description.environment
        prompt = prompt.append(system="Environment description:\n" + environment.model_dump_json(),
                               user=None if clean else "Initial measured state:\n" + episode.state.model_dump_json())
        if environment.cameras and not any(camera.has_calibration for camera in environment.cameras):
            prompt = prompt.append(system=(
                "Camera intrinsics and extrinsics are unavailable for this episode. "
                "A new capture cannot supply them. Use visible relations and measured robot feedback, "
                "and distinguish inferred coordinates from measurements."
            ))
    return prompt
