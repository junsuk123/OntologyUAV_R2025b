function t = stampToSeconds(st)
% Seconds from a builtin_interfaces/Time.
t=double(st.sec)+1e-9*double(st.nanosec);
end
