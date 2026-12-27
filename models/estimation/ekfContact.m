function x = ekfContact(x, s, E)
%EKFCONTACT Foot contact from SensorBus.foot_force with hysteresis (on above
%   E.f_on, off below E.f_off).
%#codegen
for i = 1:4
    f = s.foot_force(i);
    if x.contact(i) && f < E.f_off
        x.contact(i) = false;
    elseif ~x.contact(i) && f > E.f_on
        x.contact(i) = true;
    end
end
end
