package org.firstinspires.ftc.teamcode.pedro.Controllers.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.pedro.Utilities.Control.LowPassFilter;
import org.firstinspires.ftc.teamcode.pedro.Utilities.Control.PSVController;

public class EnhancedPowerController {
    public enum State { IDLE, SPIN_UP, HOLD, SPIN_DOWN }
    private final PSVController psv;
    private final LowPassFilter filter;
    private double target, current, output;
    private State state=State.IDLE;
    public EnhancedPowerController(double p,double s,double v,double alpha) {
        psv=new PSVController(p,s,v); filter=new LowPassFilter(alpha);
    }
    public void setCoefficients(double p,double s,double v) { psv.setCoefficients(p,s,v); }
    public void setFilterAlpha(double a) { filter.setAlpha(a); }
    public void setTarget(double t) { target=Math.max(0,t); }
    public double update(double measured,double voltage,double tolerance) {
        current=filter.update(measured);
        if (target<=0) {
            state=State.IDLE; output=0; filter.reset(measured); current=measured; return 0;
        }
        output=psv.calculate(target,current,voltage);
        if (current<target-tolerance) state=State.SPIN_UP;
        else if (current>target+tolerance) state=State.SPIN_DOWN;
        else state=State.HOLD;
        return output;
    }
    public double getCurrent() { return current; }
    public double getError() { return target-current; }
    public State getState() { return state; }
}
