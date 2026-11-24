import asyncio
from simulator_server.generated import research_simulation_pb2 as pb
from simulator_server.runtime.base import SceneConfigState, RobotConfigState
from simulator_server.services import ResearchSimulationServicer


def test_practice_metadata_reaches_reset_without_changing_task_rules():
    class Engine:
        async def reset_trial(self, context, seed):
            self.context, self.seed = context, seed
            return SceneConfigState("scene", context["task_type"], "robot", RobotConfigState("robot", [], [], []))
    engine = Engine()
    service = ResearchSimulationServicer(None, engine)
    request = pb.ResetTrialRequest(random_seed=17, trial_context=pb.TrialContext(
        trial_id="practice1", task_type="push_t", purpose="practice", calibration_id="ref1", practice_stage="guided"))
    reply = asyncio.run(service.ResetTrial(request, None))
    assert reply.ack.ok
    assert engine.seed == 17
    assert engine.context["task_type"] == "push_t"
    assert engine.context["purpose"] == "practice"
    assert engine.context["calibration_id"] == "ref1"
    assert engine.context["practice_stage"] == "guided"
