function BE = Bellman(ref,x,x_next,u,w)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% right-hand-side of bellman eq.

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

BE = stage_cost(ref,x,u) + critic(ref,x_next,w);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end