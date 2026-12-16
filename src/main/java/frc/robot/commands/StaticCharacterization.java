

package frc.robot.commands;
import java.util.Set;
import org.wpilib.command3.Coroutine;
import org.wpilib.system.Timer;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import frc.robot.Constants.TuningConstants;
import frc.robot.utils.LoggableTunedNumber;

import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.Logger;

public class StaticCharacterization implements Command {
	private final Set<Mechanism> requirements;

	@Override
	public String name() { return "StaticCharacterization"; }

	@Override
	public Set<Mechanism> requirements() { return requirements; }

	@Override
	public void run(Coroutine c) {
		reset();
		while (true) {
			update();
			if (velocitySupplier.getAsDouble() >= minVelocity.get()) return;
			c.yield();
		}
	}

  private final DoubleConsumer inputConsumer;
  private final DoubleSupplier velocitySupplier;
  private final Timer timer = new Timer();
  private double currentInput = 0.0;
  private static final LoggableTunedNumber currentRampFactor =
      new LoggableTunedNumber("StaticChar/CurrentRampPerSec", 1.0, TuningConstants.isTuningCharacterization);
  private static final LoggableTunedNumber minVelocity =
      new LoggableTunedNumber("StaticChar/MinStaticVelocity", 0.01, TuningConstants.isTuningCharacterization);
  public StaticCharacterization(
      Mechanism subsystem,
      DoubleConsumer characterizationInputConsumer,
      DoubleSupplier velocitySupplier) {
    inputConsumer = characterizationInputConsumer;
    this.velocitySupplier = velocitySupplier;
    requirements = Set.of(subsystem);
  }

  private void reset() {
    timer.restart();
  }

  private void update() {
    currentInput = timer.get() * currentRampFactor.get();
    inputConsumer.accept(currentInput);
    Logger.recordOutput("StaticChar/CurrentAmps", currentInput);
  }

  @Override
	public void onExit() {
    System.out.println("Static Characterization output: " + currentInput + " amps");
    Logger.recordOutput("StaticChar/NeededAmps", currentInput);
    timer.stop();
    inputConsumer.accept(0);

  }
}