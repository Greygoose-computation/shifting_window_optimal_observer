function data_pad = data_prep(data_raw, N)
    % Pad data with last values to make length a multiple of N
    
    % Get the length of input data
    data_len = length(data_raw);
    
    % Calculate how many elements needed to reach next multiple of N
    remainder = mod(data_len, N);
    
    % If already a multiple of N, no padding needed
    if remainder == 0
        data_pad = data_raw;
        return;
    end
    
    % Calculate number of elements to pad
    num_pad = N - remainder;
    
    % Get the last value to use for padding
    last_val = data_raw(end);
    
    % Create padding array with last value repeated
    padding = linspace(last_val,0,num_pad);  %% if there is no data for N multiples, then we give the 0 SWA ( straight drive )
    %padding = zeros(1,num_pad);
    padding = padding(:);
    
    % Concatenate original data with padding
    data_pad = [data_raw(:); padding];
end