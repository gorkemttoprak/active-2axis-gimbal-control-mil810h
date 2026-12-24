function delta = eval_fuzzy_scheduler(f, e, rate, kind)
% Input vectors in rad and rad/s. Result has one row per axis.
v = max(-1,min(1,[e(:) rate(:)]./f.span));
if strcmp(kind,'sugeno')
    a = exp(-0.5*((v(:,1)-f.centers)/f.sigma).^2);
    b = exp(-0.5*((v(:,2)-f.centers)/f.sigma).^2);
    weights = reshape(a.*reshape(b,[],1,7),numel(e),49);
    delta = ((weights*f.singleton)./sum(weights,2)).*f.gain;
elseif strcmp(kind,'mamdani')
    % Triangular input/output membership, min implication, max aggregation.
    % Centroid of the sampled union, independently for each gain.
    a = max(0,1-3*abs(v(:,1)-f.centers));
    b = max(0,1-3*abs(v(:,2)-f.centers));
    delta = zeros(numel(e),3);
    for axis = 1:numel(e)
        w = min(a(axis,:)',b(axis,:));
        idx = find(w(:)>0);
        active = f.rules(idx,:);
        shapes = reshape(f.outMF(active(:),:),numel(idx),3,[]);
        unionMF = reshape(max(min(shapes,reshape(w(idx),[],1)),[],1),3,[]);
        delta(axis,:) = (unionMF*f.grid'./sum(unionMF,2))'.*f.gain;
    end
else
    error('Unknown gain scheduler: %s',kind);
end
end
