function S = statusCodes
% LandingObservation.measurement_status: result of the most recently
% processed camera frame. The order is the order of the one-hot policy input.
S.NONE=0;             % no frame has been processed yet
S.NO_MARKER=1;        % frame received, marker not detected
S.PNP_INVALID=2;      % marker detected, no usable PnP pose
S.SYNC_INVALID=3;     % pose obtained, no valid navigation sample/transform for the capture time
S.FILTER_REJECTED=4;  % measurement formed, rejected by the tracking filter gate
S.ACCEPTED=5;         % measurement used by the tracking filter
S.names=["NONE","NO_MARKER","PNP_INVALID","SYNC_INVALID","FILTER_REJECTED","ACCEPTED"];
end
