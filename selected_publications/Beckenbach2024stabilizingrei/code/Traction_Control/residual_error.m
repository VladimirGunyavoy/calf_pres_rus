function delta_e = residual_error(ref,x,x_next,u,w)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

delta_e = critic(ref,x,w) - stage_cost(ref,x,u) - critic(ref,x_next,w);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
end