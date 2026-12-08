function result=roundEven(value)
% Python/C# ties-to-even, without an epsilon-based change to near-half inputs.
base=floor(value);fraction=value-base;
result=base+(fraction>.5 | (fraction==.5 & mod(base,2)~=0));
end
