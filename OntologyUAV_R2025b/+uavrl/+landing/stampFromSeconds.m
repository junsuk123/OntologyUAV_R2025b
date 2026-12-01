function st = stampFromSeconds(t)
% builtin_interfaces/Time from seconds. A time that does not exist yet (NaN)
% becomes the zero stamp; whether a stamp is set is carried separately
% (LandingObservation.stamp_valid).
if ~isfinite(t), t=0; end
sec=floor(t);
nanosec=round((t-sec)*1e9);
if nanosec>=1e9, sec=sec+1; nanosec=nanosec-1e9; end
st.sec=int32(sec);
st.nanosec=uint32(nanosec);
end
