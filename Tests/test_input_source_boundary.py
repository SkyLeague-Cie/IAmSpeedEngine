"""Source guards complement the native core probe; they do not compile Unreal."""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1] / "Source" / "IAmSpeed"


def body(path, signature):
    source = (ROOT / path).read_text(encoding="utf-8-sig")
    start = source.index("{", source.index(signature))
    depth = 1
    end = start + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


class InputSourceBoundary(unittest.TestCase):
    def test_consumer_has_no_unreal_action_or_controller_access(self):
        consumer = body("Components/SpeedWheeledComponent.cpp", "bool USpeedWheeledComponent::ConsumeProducedWheeledInputs")
        for forbidden in ("FInputActionValue", "GetActionValue", "GetController", "GFrameCounter", "GetWorld", "Value.Get<"):
            self.assertNotIn(forbidden, consumer)
        self.assertIn("Stream->Consume(CanonicalFrame)", consumer)

    def test_legacy_conversion_and_exclusive_route(self):
        update = body("Components/SpeedWheeledComponent.cpp", "void USpeedWheeledComponent::UpdateInputs()")
        self.assertIn("FromLegacyLocalFrame(NumFrame())", update)
        self.assertIn("if (CanonicalInputSnapshot)", update)
        self.assertIn("ValidateProducedInputFrameV2(S.Input)", update)
        self.assertIn("ApplyProducedInputFrameV2(S.Input)", update)
        self.assertIn("if (HasLegacyRemoteInputAuthority())", update)
        self.assertIn("!PrepareLegacyWheeledInput(*CanonicalFrame)", update)
        self.assertIn("bProducedInputFrameOwned = bProduced ||", update)
        self.assertNotIn("IsTestInputOverrideEnabled()", update)
        self.assertNotIn("UserInput", update)
        header = (ROOT / "Controllers/SpeedController.h").read_text()
        self.assertIn("InputProducer = nullptr;", header)
        configure = body("Controllers/SpeedController.cpp", "bool ASpeedController::ConfigureInputProducer(")
        self.assertIn("if (SpeedCar ||", configure)
        self.assertIn("FPresentationInputScope::IsActive()", configure)

    def test_no_gt_acquisition_for_new_device_producer(self):
        controller = (ROOT / "Controllers/SpeedController.cpp").read_text()
        for forbidden in ("FDeviceInputProducer", "PublishDevice", "GFrameCounter", "SetAction(", "->Produce("):
            self.assertNotIn(forbidden, controller)
        for name in ("Throttle", "StartBrake", "Brake", "StopBrake", "Steering"):
            handler = body("Controllers/SpeedController.cpp", f"void ASpeedController::{name}(")
            self.assertIn("if (InputSnapshots) return;", handler)
            for forbidden in ("InputProducer", "Publish", "SetAction", "GFrameCounter"):
                self.assertNotIn(forbidden, handler)
        for path in ("Input/InputFrame.h", "Input/InputProducer.h", "Input/DeviceInputSession.h"):
            core = (ROOT / path).read_text()
            for forbidden in ("FInputActionValue", "EnhancedInput", "PlayerController", "GFrameCounter", "IsInGameThread", "CoreMinimal.h"):
                self.assertNotIn(forbidden, core)

    def test_gt_observes_latest_only(self):
        tick = body("Controllers/SpeedController.cpp", "void ASpeedController::Tick(")
        self.assertIn("ReadLatest()", tick)
        for forbidden in ("Consume(", "Produce(", "ReadRecorded(", "SetPhys", "PublishDevice", "while", "for ("):
            self.assertNotIn(forbidden, tick)
        handler = body("Controllers/SpeedController.cpp", "void ASpeedController::HandleInputs(")
        self.assertIn("PresentationBindings.HandleInputs(Snapshot)", handler)
        self.assertNotIn("SpeedCar", handler)

    def check_publication(self, source, world):
        transaction = source.index("SpeedWorldSubsystem->PublishCanonicalFrame(Context.NumFrame")
        publish = source.index("SnapshotBuffer.Publish")  # Any overload: none may come before the transaction.
        completed = source.index("if (Publication != ECanonicalPublicationResult::Completed)")
        notify = source.index("NotifyCanonicalFramePublished(Context.NumFrame)")
        self.assertLess(transaction, publish)
        self.assertLess(publish, completed)
        self.assertLess(completed, notify)
        self.assertIn("return false;", source[completed:source.index("}", completed)])
        validate = world.index("ValidateCanonicalFrameCommit(Frame)")
        invoke = world.index("Published = Publish();")
        finalize = world.index("CommitCanonicalFrame(Frame)")
        self.assertLess(validate, invoke)
        self.assertLess(invoke, finalize)
        self.assertIn("return ECanonicalPublicationResult::ValidationFailed;", world[validate:invoke])
        self.assertIn("return ECanonicalPublicationResult::PublicationFailed;", world[invoke:finalize])
        self.assertIn("ECanonicalPublicationResult::CommitInvariantFailed", world[finalize:])

    def test_publication_follows_successful_physical_snapshot(self):
        source = body("World/Simulation/SpeedPhysicsSimulation.cpp", "bool ASpeedPhysicsSimulation::StepCanonicalFrame(")
        world = body("World/Simulation/SimulationWorld.cpp", "FSimulationWorld::PublishCanonicalFrame(")
        self.check_publication(source, world)
        guard = source.index("if (Publication != ECanonicalPublicationResult::Completed)")
        faults = {
            "snapshot published before the transaction": ("SnapshotBuffer.Publish(Snapshot);\n" + source, world),
            "bodies told before the result is known": ("NotifyCanonicalFramePublished(Context.NumFrame);\n" + source, world),
            "failed publication carries on": (source[:guard] + source[guard:].replace("return false;", "", 1), world),
            "published without validation": (source, world.replace("return ECanonicalPublicationResult::ValidationFailed;", "")),
            "committed before publication": (source, "Body.Adapter->CommitCanonicalFrame(Frame);\n" + world),
        }
        for name, (step, publication) in faults.items():
            with self.subTest(fault=name), self.assertRaises(AssertionError):
                self.check_publication(step, publication)
        consume = body("Input/InputStream.h", "std::optional<FInputFrame> Consume(")
        self.assertNotIn("Latest =", consume)

    def test_legacy_component_writers_cannot_mutate_physical_input(self):
        for name in ("SetPhysThrottleInput", "SetPhysBrakeInput", "SetPhysSteeringInput"):
            writer = body("Components/SpeedWheeledComponent.cpp", f"void USpeedWheeledComponent::{name}(")
            self.assertIn("ensureMsgf(false", writer)
            for mutation in ("WheeledPhysicalInput.", ".store(", "FScopeLock", "SyncWheeledPhysicalInputToState("):
                self.assertNotIn(mutation, writer)
        writer = body("Components/SpeedWheeledComponent.cpp", "void USpeedWheeledComponent::SetTestInputOverrideEnabled(")
        self.assertLess(writer.index("FPresentationInputScope::IsActive()"), writer.index(".store("))

    def test_teardown_bypasses_presentation_guard_and_disables_old_stream(self):
        setter = body("Components/SpeedWheeledComponent.cpp", "void USpeedWheeledComponent::SetFrameInputStream(")
        self.assertIn("if (Stream && Speed::Input::FPresentationInputScope::IsActive()) return;", setter)
        self.assertLess(setter.index("FrameInputStream->Deactivate()"), setter.index("FrameInputStream = MoveTemp(Stream)"))
        detach = body("Controllers/SpeedController.cpp", "void ASpeedController::OnUnPossess(")
        self.assertLess(detach.index("ReleaseInputLifecycle()"), detach.index("Super::OnUnPossess()"))
        release = body("Controllers/SpeedController.cpp", "bool ASpeedController::ReleaseInputLifecycle(")
        self.assertLess(release.index("ReleaseInputSessionV2()"), release.index("InputSnapshots->Deactivate()"))
        self.assertLess(release.index("SetFrameInputStream(nullptr)"), release.index("InputSnapshots.reset()"))
        self.assertIn("if (InputSessionV2) return;", detach)

    def test_override_observes_skip_failure(self):
        consumer = body("Components/SpeedWheeledComponent.cpp", "bool USpeedWheeledComponent::ConsumeProducedWheeledInputs")
        self.assertIn("const bool bSkipped = Stream->Skip(CanonicalFrame)", consumer)
        self.assertIn("ensureMsgf(bSkipped", consumer)

    def test_worker_owns_no_controller_reference(self):
        stream = (ROOT / "Input/InputStream.h").read_text()
        self.assertNotIn("APlayerController", stream)
        self.assertNotIn("UObject*", stream)
        self.assertIn("std::shared_ptr<IInputProducer>", stream)
        self.assertIn("std::lock_guard<std::mutex>", stream)
        controller = (ROOT / "Controllers/SpeedController.cpp").read_text()
        self.assertIn("SpeedCar->SetFrameInputStream(nullptr)", controller)
        self.assertIn("InputSnapshots.reset()", controller)


    def test_test_producer_uses_shared_player_target_boundary(self):
        consumer = body("Components/SpeedWheeledComponent.cpp", "bool USpeedWheeledComponent::ConsumeProducedWheeledInputs")
        self.assertIn("ReadDrivingInputTargets(Frame, CanonicalFrame)", consumer)
        for field in ("ThrottleValue", "BrakeValue", "SteeringValue"):
            self.assertIn("Targets." + field, consumer)
        self.assertNotIn("GetActions()[", consumer)
        producer = (ROOT / "Input/Testing/TestInputProducer.h").read_text()
        self.assertIn("final : public IInputProducer", producer)
        self.assertNotIn("EnhancedInput", producer)
        self.assertNotIn("CoreMinimal.h", producer)
        self.assertNotIn("Windows.h", producer)

if __name__ == "__main__":
    unittest.main()
