import * as React from 'react';

import { cn } from '@/lib/utils';

const VARIANTS = {
  primary: 'bg-primary text-primary-foreground hover:bg-primary/85',
  stop: 'bg-stop font-semibold text-stop-foreground hover:bg-stop/85',
  quiet: 'bg-muted hover:bg-foreground/15',
  ghost: 'text-muted-foreground hover:bg-muted hover:text-foreground',
};

interface ButtonProps extends React.ComponentPropsWithRef<'button'> {
  variant?: keyof typeof VARIANTS;
}

export function Button({
  className,
  variant = 'quiet',
  type = 'button',
  ...props
}: ButtonProps) {
  return (
    <button
      type={type}
      className={cn(
        'inline-flex h-11 shrink-0 items-center justify-center gap-2 whitespace-nowrap rounded-md px-4 text-sm font-medium outline-none transition-[background-color,color,transform] duration-150 focus-visible:ring-2 focus-visible:ring-brand focus-visible:ring-offset-2 focus-visible:ring-offset-background active:scale-[0.97] disabled:pointer-events-none disabled:opacity-50 pointer-fine:h-10 [&_svg]:size-4 [&_svg]:shrink-0',
        VARIANTS[variant],
        className
      )}
      {...props}
    />
  );
}
