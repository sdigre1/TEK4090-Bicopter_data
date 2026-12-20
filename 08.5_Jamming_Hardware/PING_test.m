IPADRR = '172.20.10.12';

% 1) Is the board on the Wi-Fi?
[~, out] = system("ping -n 3 -w 1000 " + IPADRR);
if contains(out, "TTL=")
    disp("Ping OK: Arduino is on the network at " + IPADRR)
else
    disp("No ping reply:"), disp(out)
end

% 2) Is the bi-copter program listening on port 25000?
try
    t = tcpclient(IPADRR, 25000, "ConnectTimeout", 3);
    disp("TCP OK: bi-copter program is listening"); clear t
catch
    disp("Ping may work, but nothing is listening on port 25000")
end